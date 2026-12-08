use super::*;
use serde_json::json;

struct Rig {
    kin: Arc<KinModelHub>,
    cfgs: Arc<PublishedConfigHub>,
    owner: Arc<AtomicU8>,
}

impl Rig {
    fn new() -> Self {
        Self::with_config(crate::model::ArmConfig::rebot_dm())
    }

    fn with_config(cfg: crate::model::ArmConfig) -> Self {
        let inner = crate::supervisor::SupervisorInner::new(cfg);
        let cfgs = Arc::new(PublishedConfigHub::new(
            PublishedConfig::from_inner(&inner),
            0,
        ));
        let kin = Arc::new(KinModelHub::new(0x5eed));
        let owner = Arc::new(AtomicU8::new(OWNER_EXECUTOR));
        let rig = Self { kin, cfgs, owner };
        rig.activate(&rig.cfgs.latest().unwrap(), 0.02);
        rig
    }

    fn activate(&self, cfg: &PublishedConfig, period: f64) -> u64 {
        self.kin.set_live_served_period(period);
        let hash = self.kin.content_hash(cfg, period.to_bits());
        assert_ne!(hash, 0);
        self.kin.publish_active_kin_hash(hash);
        hash
    }

    fn commit(&self, update: impl FnOnce(&mut PublishedConfig)) -> u64 {
        let mut new = (*self.cfgs.latest().unwrap()).clone();
        update(&mut new);
        let hash = self.activate(&new, 0.02);
        self.cfgs.publish(new, 0);
        hash
    }

    fn check(&self) {
        self.kin.worker_check(&self.cfgs, || self.is_executor());
    }

    fn is_executor(&self) -> bool {
        self.owner.load(Ordering::Acquire) == OWNER_EXECUTOR
    }

    fn start_worker(&self, period: Duration) {
        self.kin
            .spawn_worker(&self.cfgs, Arc::clone(&self.owner), period);
    }

    fn assert_model(&self, hash: u64) -> Arc<PublishedKinModel> {
        let m = self
            .kin
            .model_and_capability(|| self.is_executor())
            .0
            .expect("verified model");
        assert_eq!(m.kin_hash, hash);
        assert_eq!(m.self_test, Ok(()));
        assert_eq!(m.model_rev, format!("{hash:016x}"));
        assert_eq!(self.kin.observation_rev().unwrap().as_str(), m.model_rev);
        assert_eq!(self.kin.servo_kin_hash(Some(&json!(m.model_rev))), Ok(hash));
        m
    }

    fn clear_limits(&self, mutate: impl FnOnce(&mut PublishedConfig)) -> u64 {
        let mut cfg = (*self.cfgs.latest().unwrap()).clone();
        mutate(&mut cfg);
        let limits: Vec<_> = cfg
            .config
            .limits
            .iter()
            .map(|l| [l.min_position, l.max_position, l.max_velocity])
            .collect();
        self.kin.request_limits_publication(&limits);
        self.activate(&cfg, 0.02)
    }

    fn handback(&self) {
        self.owner
            .store(crate::supervisor::OWNER_LEGACY, Ordering::Release);
        self.kin.publish_active_kin_hash(0);
    }

    fn wait_for_token(&self, hash: u64) {
        let deadline = std::time::Instant::now() + Duration::from_millis(500);
        while self.kin.observation_rev() != Some(label(hash)) {
            assert!(
                std::time::Instant::now() < deadline,
                "worker did not expose {hash:016x}"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }
}

#[test]
fn servo_model_rev_requires_exact_lowercase_hex() {
    let hub = KinModelHub::new(0xabc);
    let hash = 0x0123_4567_89ab_cdef;
    hub.set_hash_for_test(hash);
    let rev = hub.observation_rev().unwrap();
    assert_eq!(rev.as_str(), "0123456789abcdef");
    assert_eq!(hub.servo_kin_hash(None), Ok(0));
    assert_eq!(hub.servo_kin_hash(Some(&json!(rev.as_str()))), Ok(hash));
    assert_eq!(
        hub.servo_kin_hash(Some(&json!(12))),
        Err("invalid_model_rev")
    );
    for bad in [
        "0123456789ABCDEF",
        "0000000000000000",
        "123456789abcdef",
        "00123456789abcdef",
        "0000000000000abc-7-0123abcd",
        "0123456789abcdeg",
    ] {
        assert_eq!(
            hub.servo_kin_hash(Some(&json!(bad))),
            Err("invalid_model_rev"),
            "{bad}"
        );
    }
    assert_eq!(
        hub.servo_kin_hash(Some(&json!("0123456789abcdea"))),
        Err("model_stale")
    );
    hub.publish_active_kin_hash(hash + 1);
    assert_eq!(
        hub.servo_kin_hash(Some(&json!(rev.as_str()))),
        Err("model_stale")
    );
    assert!(hub.observation_rev().is_none());
    assert!(hub.rev_for(hash + 1).is_none());
}

#[test]
fn joint_zero_changes_the_content_hash() {
    let rig = Rig::new();
    rig.check();
    let first = rig.assert_model(rig.kin.active_kin_hash());
    let next_hash = rig.commit(|cfg| cfg.joint_zero_offsets = vec![0.01; cfg.config.dof]);
    assert_ne!(next_hash, first.kin_hash);
    assert!(rig.kin.observation_rev().is_none());
    rig.check();
    let second = rig.assert_model(next_hash);
    assert_ne!(first.sha256, second.sha256);
    assert_eq!(
        second.snapshot.joint_zero_offsets,
        vec![0.01; second.snapshot.dof]
    );
}

#[test]
fn activation_ahead_of_publication_and_a_to_b_to_a() {
    let rig = Rig::new();
    let a_cfg = rig.cfgs.latest().unwrap();
    let a_hash = rig.kin.active_kin_hash();
    rig.check();
    let a = rig.assert_model(a_hash);
    let mut b_cfg = (*a_cfg).clone();
    b_cfg.config.tcp_offset = [0.0, 0.0, 0.02];
    let b_hash = rig.activate(&b_cfg, 0.02);
    assert_ne!(b_hash, a_hash);
    rig.check();
    assert!(rig.kin.observation_rev().is_none());
    assert!(rig.kin.model_and_capability(|| true).0.is_none());
    rig.cfgs.publish(b_cfg, 0);
    rig.check();
    let b = rig.assert_model(b_hash);
    assert_ne!(a.model_rev, b.model_rev);
    assert_eq!(b.snapshot.tcp_offset, [0.0, 0.0, 0.02]);

    assert_eq!(rig.activate(&a_cfg, 0.02), a_hash);
    assert!(rig.kin.observation_rev().is_none());
    rig.cfgs.publish((*a_cfg).clone(), 0);
    rig.check();
    assert_eq!(rig.assert_model(a_hash).model_rev, a.model_rev);
}

#[test]
fn period_flip_withdraws_before_the_worker_checks() {
    let rig = Rig::new();
    let cfg = rig.cfgs.latest().unwrap();
    rig.check();
    let a = rig.assert_model(rig.kin.active_kin_hash());
    assert_eq!(a.snapshot.served_period_s, 0.02);
    let alternate = rig.activate(&cfg, 0.04);
    assert_ne!(alternate, a.kin_hash);
    let mut sampled = Some(label(a.kin_hash));
    rig.kin.filter_sampled(&mut sampled, true);
    assert!(sampled.is_none());
    assert!(
        rig.kin.observation_rev().is_none(),
        "the owner already changed cadence"
    );
    rig.check();
    let b = rig.assert_model(alternate);
    assert_eq!(b.snapshot.served_period_s, 0.04);
    assert_ne!(b.model_rev, a.model_rev);

    let restored = rig.activate(&cfg, 0.02);
    assert_eq!(restored, a.kin_hash);
    assert!(
        rig.kin.observation_rev().is_none(),
        "the owner restored cadence before the worker check"
    );
    rig.check();
    let c = rig.assert_model(restored);
    assert_eq!(c.model_rev, a.model_rev);
    assert_eq!(c.snapshot.served_period_s, 0.02);
}

#[test]
fn so_arm101_mock_publishes_live_20ms_and_scheduled_40ms_models() {
    let cfg = crate::model::ArmConfig::from_profile_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/profiles/so_arm101.json"
    ))
    .unwrap();
    let rig = Rig::with_config(cfg);
    let pub_cfg = rig.cfgs.latest().unwrap();
    let mock_hash = rig.activate(&pub_cfg, 0.02);
    rig.check();
    let mock_model = rig.assert_model(mock_hash);
    assert_eq!(mock_model.self_test, Ok(()));
    assert_eq!(mock_model.snapshot.served_period_s, 0.02);
    assert!((mock_model.snapshot.caps.linear_mps - 0.09).abs() < 1e-12);
    assert!((mock_model.snapshot.caps.angular_rps - 0.3).abs() < 1e-12);
    assert!(rig.kin.observation_rev().is_some());

    let sched_hash = rig.activate(&pub_cfg, 0.04);
    assert_ne!(sched_hash, mock_hash);
    assert!(
        rig.kin.observation_rev().is_none(),
        "old token must be withdrawn immediately when cadence changes"
    );
    rig.check();
    let sched_model = rig.assert_model(sched_hash);
    assert_eq!(sched_model.self_test, Ok(()));
    assert_eq!(sched_model.snapshot.served_period_s, 0.04);
    assert_ne!(sched_model.model_rev, mock_model.model_rev);
}

#[test]
fn cached_token_is_hidden_during_handback_and_before_take_back_commit() {
    let rig = Rig::new();
    rig.check();
    let hash = rig.kin.active_kin_hash();
    let rev = rig.kin.observation_rev();
    assert!(rev.is_some());

    rig.handback();
    let mut sampled = rev;
    rig.kin.filter_sampled(&mut sampled, rig.is_executor());
    assert!(sampled.is_none());
    assert!(rig.kin.model_and_capability(|| false).0.is_none());
    assert!(rig.kin.observation_rev().is_none());

    assert_eq!(rig.activate(&rig.cfgs.latest().unwrap(), 0.02), hash);
    let mut sampled = rev;
    rig.kin.filter_sampled(&mut sampled, rig.is_executor());
    assert!(
        sampled.is_none(),
        "matching content alone does not imply committed ownership"
    );
    assert!(rig.kin.model_and_capability(|| false).0.is_none());

    rig.owner.store(OWNER_EXECUTOR, Ordering::Release);
    assert_eq!(rig.assert_model(hash).model_rev, rev.unwrap().as_str());
}

#[test]
fn a_worker_sample_cannot_expose_after_handback() {
    let rig = Rig::new();
    let mode = Arc::clone(&rig.owner);
    let kin = Arc::downgrade(&rig.kin);
    *rig.kin.before_model_install.lock().unwrap() = Some(Box::new(move || {
        mode.store(crate::supervisor::OWNER_LEGACY, Ordering::Release);
        kin.upgrade().unwrap().publish_active_kin_hash(0);
    }));
    rig.check();
    assert!(rig.kin.current().is_none());
    assert!(rig.kin.observation_rev().is_none());
    assert!(rig
        .kin
        .model_and_capability(|| rig.is_executor())
        .0
        .is_none());
    let restored = rig.activate(&rig.cfgs.latest().unwrap(), 0.02);
    rig.owner.store(OWNER_EXECUTOR, Ordering::Release);
    rig.check();
    rig.assert_model(restored);
}

#[test]
fn an_in_flight_build_cannot_stamp_stale_content_after_256_owner_transitions() {
    let rig = Rig::new();
    let before = rig.kin.active_kin_hash();
    let mut changed = (*rig.cfgs.latest().unwrap()).clone();
    changed.config.tcp_offset = [0.0, 0.0, 0.02];
    let after = rig.kin.content_hash(&changed, 0.02f64.to_bits());
    assert_ne!(before, after);
    let mode = Arc::clone(&rig.owner);
    let kin = Arc::downgrade(&rig.kin);
    *rig.kin.before_model_install.lock().unwrap() = Some(Box::new(move || {
        let kin = kin.upgrade().unwrap();
        for _ in 0..128 {
            mode.store(crate::supervisor::OWNER_LEGACY, Ordering::Release);
            kin.publish_active_kin_hash(0);
            kin.publish_active_kin_hash(after);
            mode.store(OWNER_EXECUTOR, Ordering::Release);
        }
    }));
    rig.check();
    assert!(rig.kin.current().is_none());
    assert!(rig.kin.observation_rev().is_none());
    assert_eq!(
        rig.kin.servo_kin_hash(Some(&json!(label(before).as_str()))),
        Err("model_stale")
    );
    rig.cfgs.publish(changed, 0);
    rig.check();
    assert_eq!(
        rig.assert_model(after).snapshot.tcp_offset,
        [0.0, 0.0, 0.02]
    );
}

#[test]
fn a_torn_clear_read_never_publishes_and_the_next_poll_recovers() {
    let rig = Arc::new(Rig::new());
    rig.check();
    let base = rig.cfgs.latest().unwrap();
    let lo = base.config.limits[0].min_position + 0.02;
    let hi = base.config.limits[0].max_position - 0.03;
    let velocity = base.config.limits[0].max_velocity * 0.9;
    let first = rig.clear_limits(|cfg| cfg.config.limits[0].max_position -= 0.01);
    let (read, pause) = std::sync::mpsc::sync_channel(0);
    let (resume, wait) = std::sync::mpsc::sync_channel(0);
    *rig.kin.after_first_limit_word.lock().unwrap() = Some(Box::new(move || {
        read.send(()).unwrap();
        wait.recv_timeout(Duration::from_secs(2)).unwrap();
    }));
    let worker = Arc::clone(&rig);
    let jh = std::thread::spawn(move || worker.check());
    pause.recv_timeout(Duration::from_secs(2)).unwrap();
    // The next Clear writes its side words before committing its active hash.
    let mut second_config = (*base).clone();
    let limit = &mut second_config.config.limits[0];
    (limit.min_position, limit.max_position, limit.max_velocity) = (lo, hi, velocity);
    let limits: Vec<_> = second_config.config.limits.iter()
        .map(|l| [l.min_position, l.max_position, l.max_velocity])
        .collect();
    rig.kin.request_limits_publication(&limits);
    assert_eq!(rig.kin.active_kin_hash(), first);
    resume.send(()).unwrap();
    jh.join().unwrap();
    assert!(
        Arc::ptr_eq(&base, &rig.cfgs.latest().unwrap()),
        "torn limits reached the config hub"
    );
    assert!(rig.kin.observation_rev().is_none());
    assert!(rig.kin.model_and_capability(|| true).0.is_none());

    let second = rig.activate(&second_config, 0.02);
    assert_ne!(first, second);
    rig.check();
    let model = rig.assert_model(second);
    assert_eq!(model.snapshot.position_limits[0], [lo, hi]);
    let cfg = rig.cfgs.latest().unwrap();
    let l = &cfg.config.limits[0];
    assert_eq!(
        [l.min_position, l.max_position, l.max_velocity],
        [lo, hi, velocity]
    );
}

#[test]
fn verified_clear_limits_return_the_token_without_fetching() {
    let rig = Rig::new();
    rig.start_worker(Duration::from_millis(5));
    let a = rig.kin.active_kin_hash();
    rig.wait_for_token(a);
    let max = rig.cfgs.latest().unwrap().config.limits[0].max_position - 0.01;
    let b = rig.clear_limits(|cfg| cfg.config.limits[0].max_position = max);
    assert_ne!(a, b);
    rig.wait_for_token(b);
    rig.kin.stop_worker();
    assert_eq!(
        rig.cfgs.latest().unwrap().config.limits[0].max_position,
        max
    );
    assert_eq!(rig.assert_model(b).snapshot.position_limits[0][1], max);
}

#[test]
fn a_matching_newer_config_wins_over_the_clear_side_store() {
    let rig = Rig::new();
    let clear = rig.clear_limits(|cfg| cfg.config.limits[0].max_position -= 0.01);
    let current = rig.commit(|cfg| cfg.config.limits[0].max_position -= 0.02);
    assert_ne!(clear, current);
    let latest = rig.cfgs.latest().unwrap();
    rig.check();
    assert!(Arc::ptr_eq(&latest, &rig.cfgs.latest().unwrap()));
    assert_eq!(
        rig.assert_model(current).snapshot.position_limits[0][1],
        latest.config.limits[0].max_position
    );
}

#[cfg(target_os = "linux")]
#[test]
fn worker_thread_is_named_sched_other_stoppable_and_cheap() {
    fn workers() -> Vec<i32> {
        std::fs::read_dir("/proc/self/task")
            .unwrap()
            .filter_map(|e| {
                let e = e.ok()?;
                let comm = std::fs::read_to_string(e.path().join("comm")).ok()?;
                (comm.trim() == "armd-kin-model")
                    .then(|| e.file_name().to_string_lossy().parse().ok())
                    .flatten()
            })
            .collect()
    }

    let before = workers().len();
    let rig = Rig::new();
    rig.start_worker(Duration::from_millis(20));
    rig.wait_for_token(rig.kin.active_kin_hash());
    let tids = workers();
    assert_eq!(tids.len(), before + 1, "one named worker thread");
    for tid in &tids {
        // SAFETY: querying the policy of a thread of this process.
        let policy = unsafe { libc::sched_getscheduler(*tid) };
        assert_eq!(policy, libc::SCHED_OTHER, "worker policy");
    }
    let c0 = rig.kin.worker_checks();
    std::thread::sleep(Duration::from_millis(500));
    let checks = rig.kin.worker_checks() - c0;
    let per_s = checks as f64 / 0.5;
    let n = 20_000u32;
    let t = std::time::Instant::now();
    for _ in 0..n {
        rig.check();
    }
    let ns = t.elapsed().as_nanos() as f64 / f64::from(n);
    eprintln!("armd-kin-model: {per_s:.1} wakeups/s, {ns:.0} ns per idle check");
    assert!(checks > 0 && per_s <= 60.0, "{per_s} wakeups/s (checks={checks})");
    rig.kin.stop_worker();
    // pthread_join can return slightly before the kernel removes /proc/self/task/<tid>.
    let reap_deadline = std::time::Instant::now() + Duration::from_millis(500);
    while workers().len() != before && std::time::Instant::now() < reap_deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(workers().len(), before, "worker joined on stop");
    rig.kin.stop_worker();
}

#[test]
fn hashing_and_token_checks_do_not_wait_for_worker_locks() {
    let rig = Rig::new();
    let cfg = rig.cfgs.latest().unwrap();
    rig.check();
    let kin = Arc::clone(&rig.kin);
    let hash = kin.active_kin_hash();
    let build = kin.build.lock().unwrap();
    let model = kin.current.write().unwrap();
    let (tx, rx) = std::sync::mpsc::channel();
    let reader = Arc::clone(&kin);
    let read = std::thread::spawn(move || {
        let calculated = reader.content_hash(&cfg, 0.02f64.to_bits());
        let token = reader.rev_for(calculated).unwrap();
        let wire = serde_json::Value::String(token.as_str().into());
        tx.send((calculated, reader.servo_kin_hash(Some(&wire)))).unwrap();
    });
    let observed = rx.recv_timeout(Duration::from_secs(2));
    drop(model);
    drop(build);
    read.join().unwrap();
    assert_eq!(observed.unwrap(), (hash, Ok(hash)));
}

#[test]
fn a_clear_overlay_cannot_promote_after_handback() {
    let rig = Arc::new(Rig::new());
    rig.check();
    let base = rig.cfgs.latest().unwrap();
    let hash = rig.clear_limits(|cfg| cfg.config.limits[0].max_position -= 0.1);
    let weak = Arc::downgrade(&rig);
    *rig.kin.before_clear_promotion.lock().unwrap() = Some(Box::new(move || {
        weak.upgrade().unwrap().handback();
    }));
    rig.check();
    assert!(Arc::ptr_eq(&base, &rig.cfgs.latest().unwrap()));
    assert!(rig.kin.model_and_capability(|| rig.is_executor()).0.is_none());

    rig.kin.publish_active_kin_hash(hash);
    rig.owner.store(OWNER_EXECUTOR, Ordering::Release);
    rig.check();
    assert_eq!(rig.assert_model(hash).snapshot.position_limits[0][1],
        base.config.limits[0].max_position - 0.1);
}

#[test]
fn endpoint_rechecks_content_after_sampling_committed_ownership() {
    let rig = Rig::new();
    rig.check();
    let a = rig.kin.active_kin_hash();
    let mut changed = (*rig.cfgs.latest().unwrap()).clone();
    changed.config.tcp_offset[2] += 0.001;
    let b = rig.kin.content_hash(&changed, 0.02f64.to_bits());
    assert_ne!(a, b);

    rig.owner.store(crate::supervisor::OWNER_TRANSFERRING, Ordering::Release);
    let (model, _) = rig.kin.model_and_capability(|| {
        rig.handback();
        rig.kin.publish_active_kin_hash(b);
        rig.owner.store(OWNER_EXECUTOR, Ordering::Release);
        rig.is_executor()
    });
    assert!(model.is_none(), "the endpoint mixed A with B's committed owner");
}

#[test]
fn jog_gen_exhaustion_disables_model_and_capability() {
    let rig = Rig::new();
    rig.check();
    let hash = rig.kin.active_kin_hash();
    assert!(rig.kin.rev_for(hash).is_some());
    assert!(rig.kin.observation_rev().is_some());

    rig.kin.set_jog_gen_exhausted();
    assert!(rig.kin.rev_for(hash).is_none());
    assert!(rig.kin.observation_rev().is_none());
    let (model, cap) = rig.kin.model_and_capability(|| true);
    assert!(model.is_none());
    assert!(!cap.available);
    assert_eq!(cap.model_rev, None);
    assert_eq!(cap.reason.as_deref(), Some("jog_gen_exhausted"));
}
