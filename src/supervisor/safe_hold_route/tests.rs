use super::*;
use crate::driver::{ArmDriver, ArmDriverError, JointTarget};
use crate::model::{ArmConfig, JointState};
use crate::rt_core::executor::{EstopAck, EstopWait};
use crate::rt_core::safe_hold::{SafeHoldBuffers, SafeHoldReason};

#[derive(Default)]
struct NoBus {
    report_hold: bool,
}

impl ArmDriver for NoBus {
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        unreachable!("SAFE-HOLD uses the bounded feedback method")
    }

    fn write_joint_targets(&mut self, _: &[JointTarget]) -> Result<(), ArmDriverError> {
        unreachable!("no feedback and no hold targets")
    }

    fn write_measured_hold_masked(
        &mut self,
        mask: u64,
        targets: &[JointTarget],
    ) -> Result<crate::driver::HoldPassReport, ArmDriverError> {
        assert!(self.report_hold);
        assert_eq!(mask, 1);
        let mut report = crate::driver::HoldPassReport::empty(targets.len());
        report.sent_any = true;
        report.joint_status[0] = crate::driver::JointHoldStatus::Held;
        Ok(report)
    }

    fn set_torque(&mut self, _: bool) -> Result<(), ArmDriverError> {
        unreachable!("Stop and E-stop preserve the idle hold")
    }

    fn read_joint_states_safe_hold(
        &mut self,
        _: &mut Vec<JointState>,
        _: Instant,
        _: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        Ok((0, false))
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.fill(None);
    }
}

#[tokio::test]
async fn safe_hold_entry_preserves_prior_registry_ack_and_completes_pending_waiter() {
    let config = ArmConfig::default();
    let supervisor = ArmSupervisor::new(config.clone());
    let first = supervisor.begin_e_stop_checked();
    let second = supervisor.begin_e_stop_checked();
    let receiver = {
        let mut registry = supervisor.estop_reg.lock().unwrap();
        registry.record_ack(EstopAck {
            first_gen: 1,
            last_gen: 1,
            state: Arc::new(SafetyState::EStop),
            epoch: 42,
        });
        match registry.register_or_resolve(2) {
            EstopWait::Pending(rx) => rx,
            EstopWait::Resolved(_) => panic!("request 2 has no executor ACK"),
        }
    };
    let hold = supervisor.legacy_safe_hold_control();
    hold.mark_active(SafeHoldReason::ControlPanic);

    assert_eq!(
        supervisor.finish_e_stop_checked(first).await.unwrap(),
        (SafetyState::EStop, 42)
    );
    assert_eq!(supervisor.test_requested_estop_count(), 2);
    let mut buffers = SafeHoldBuffers::from_config(&config, Duration::from_millis(20));
    buffers.attach_stop_mirrors(supervisor.estop_state.clone(), Default::default(), None);

    let mut waiting = std::pin::pin!(supervisor.await_estop_waiter(2, receiver));
    assert!(futures_util::poll!(&mut waiting).is_pending());
    let now = Instant::now();
    buffers.last_fresh_positions[0] = Some(0.25);
    buffers.step_driver(
        &mut NoBus { report_hold: true },
        &hold,
        now + Duration::from_millis(20),
        &mut || now,
    );
    assert_eq!(
        waiting.await.unwrap(),
        (SafetyState::EStop, supervisor.estop_epoch())
    );
    assert_eq!(
        supervisor.finish_e_stop_checked(second).await.unwrap().0,
        SafetyState::EStop
    );

    let third = supervisor.begin_e_stop_checked();
    let Err(ArmError::Rejected { status, code, .. }) =
        supervisor.finish_e_stop_checked(third).await
    else {
        panic!("an unapplied generation must time out");
    };
    assert_eq!((status, code.as_str()), (503, "ESTOP_UNCONFIRMED"));
    assert!(supervisor.estop_state.is_latched());
    let obs = supervisor.observation().await.unwrap();
    let status = obs.safe_hold.unwrap();
    assert_eq!(status.writer_sequence, 1);
    assert_eq!((status.estop_requested, status.estop_applied), (3, 2));
    assert!(!status.sample_valid);
    assert!(!obs.feedback_valid);
}

#[tokio::test]
async fn safe_hold_stop_validates_connection_and_waits_for_completed_tick() {
    let config = ArmConfig::default();
    let supervisor = ArmSupervisor::new(config.clone());
    // Enter with an existing owner Stop generation. SAFE-HOLD receipts must
    // leave this generation untouched.
    supervisor.inner.write().await.advance_stop_generation();
    let hold = supervisor.legacy_safe_hold_control();
    hold.mark_active(SafeHoldReason::ControlPanic);
    supervisor.estop_state.latch();
    let route = || supervisor.safety_route().unwrap();
    let stop = UrgentStop {
        connection: crate::model::HolderLabel::try_new("ws-test").unwrap(),
        lease_generation: 0,
        epoch: None,
        request_id: 1,
        request_id_valid: true,
        body_error: None,
    };
    assert!(matches!(
        supervisor.stop_in_safe_hold(route(), stop, false).await,
        Err(ArmError::Rejected { status: 403, ref code, .. }) if code == "AUTH_REQUIRED"
    ));
    assert_eq!(
        supervisor
            .stop_in_safe_hold(
                route(),
                UrgentStop {
                    request_id_valid: false,
                    ..stop
                },
                true
            )
            .await
            .unwrap(),
        UrgentStopOutcome::InvalidRequestId,
    );
    assert!(matches!(
        supervisor
            .stop_in_safe_hold(
                route(),
                UrgentStop {
                    body_error: Some("invalid body"),
                    ..stop
                },
                true
            )
            .await,
        Ok(UrgentStopOutcome::InvalidBody { .. }),
    ));
    assert_eq!(hold.endpoint.stops.current(), 0);

    let mut pending = std::pin::pin!(supervisor.stop_in_safe_hold(route(), stop, true));
    assert!(futures_util::poll!(&mut pending).is_pending());
    assert_eq!(hold.endpoint.stops.current(), 1);
    assert_eq!(hold.endpoint.stops.applied(), 0);
    assert!(futures_util::poll!(&mut pending).is_pending());

    let now = Instant::now();
    let mut buffers = SafeHoldBuffers::from_config(&config, Duration::from_millis(20));
    buffers.step_driver(
        &mut NoBus::default(),
        &hold,
        now + Duration::from_millis(20),
        &mut || now,
    );
    assert_eq!(
        pending.await.unwrap(),
        UrgentStopOutcome::Applied {
            stop_generation: 1,
            applied_to_motion: false,
            epoch: supervisor.estop_epoch(),
            safety_state: Arc::new(SafetyState::EStop),
            is_torqued: true,
            control_mode_gravity_comp: false,
        }
    );
    assert!(supervisor.estop_state.is_latched());
    assert_eq!(supervisor.stop_generation(), 1);
}

#[tokio::test]
async fn safe_hold_rest_gate_keeps_observation_and_leaves_stop_unregistered() {
    use axum::body::Body;
    use axum::http::{Method, Request, StatusCode};
    use tower::ServiceExt;

    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    supervisor
        .legacy_safe_hold_control()
        .mark_active(SafeHoldReason::ControlPanic);
    let router = crate::api::create_router(supervisor, crate::auth::OperatorAuth::disabled());
    let request = |method, path| {
        let router = router.clone();
        async move {
            router
                .oneshot(
                    Request::builder()
                        .method(method)
                        .uri(path)
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap()
        }
    };
    let observation = request(Method::GET, "/api/v1/observation").await;
    assert_eq!(observation.status(), StatusCode::OK);
    let body = axum::body::to_bytes(observation.into_body(), 64 * 1024)
        .await
        .unwrap();
    let observation: ArmObservation = serde_json::from_slice(&body).unwrap();
    let hold = observation.safe_hold.unwrap();
    assert_eq!(hold.writer_sequence, 0);
    assert_eq!(hold.sample_age_ms, None);
    assert!(!hold.sample_valid);
    assert!(observation.is_torqued);

    assert_eq!(
        request(Method::POST, "/api/v1/motion/stop").await.status(),
        StatusCode::NOT_FOUND
    );
    assert_eq!(
        request(Method::POST, "/api/v1/torque").await.status(),
        StatusCode::SERVICE_UNAVAILABLE
    );
}

#[tokio::test]
async fn cached_route_follows_legacy_detach_with_writer_mutex_contended() {
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::default()));
    let control = supervisor.legacy_safe_hold_control();
    control.mark_active(SafeHoldReason::ControlPanic);
    let writer = supervisor.active_writer.lock().unwrap();
    supervisor.owner_mode.store(OWNER_FAILED, Ordering::Release);

    let (send, receive) = std::sync::mpsc::channel();
    let reader = std::thread::spawn({
        let supervisor = supervisor.clone();
        move || send.send(supervisor.safety_route().map(|route| (route.owner, route.control)))
    });
    let result = receive.recv_timeout(Duration::from_secs(1));
    drop(writer);
    let _ = reader.join().unwrap();
    let (owner, routed_control) = result.expect("routing waited for writer mutex").unwrap();
    assert_eq!(owner, crate::model::EffectiveOwner::Failed);
    assert!(Arc::ptr_eq(&control, &routed_control));
}

#[tokio::test]
async fn both_stop_entries_report_exited_safe_hold_writer() {
    let supervisor = ArmSupervisor::new(ArmConfig::default());
    let control = supervisor.legacy_safe_hold_control();

    let stop = UrgentStop {
        connection: "test-stop".into(),
        lease_generation: 0,
        epoch: Some(supervisor.estop_epoch()),
        request_id: 1,
        request_id_valid: true,
        body_error: None,
    };
    let assert_exited = |error| match error {
        ArmError::Rejected { status, code, message } => {
            assert_eq!(status, 503);
            assert_eq!(code, "STOP_UNCONFIRMED");
            assert_eq!(message, WRITER_EXITED);
        }
        other => panic!("unexpected Stop error: {other}"),
    };

    let mut guard = supervisor.inner.write().await;
    let mut pending = std::pin::pin!(supervisor.urgent_stop(stop));
    assert!(futures_util::poll!(&mut pending).is_pending());
    guard.detached = true;
    control.mark_active(SafeHoldReason::ControlPanic);
    supervisor.owner_mode.store(OWNER_FAILED, Ordering::Release);
    control.mark_exited();
    drop(guard);

    assert_exited(pending.await.unwrap_err());
    assert_exited(supervisor.try_enqueue_executor_urgent_stop(stop).err().unwrap());
    assert_exited(supervisor.urgent_stop(stop).await.unwrap_err());
    assert_eq!(control.endpoint.stops.current(), 0);

    // A watchdog-tripped writer with confirmed disarm can exit before entering
    // SAFE-HOLD. The cached Executor route still carries its terminal status.
    let supervisor = ArmSupervisor::new(ArmConfig::default());
    let control = Arc::new(SafeHoldControl::new());
    supervisor.owner_mode.store(OWNER_EXECUTOR, Ordering::Release);
    supervisor.safe_hold_routing.store(Arc::new(SafeHoldRouting {
        route: Some(SafeHoldRoute {
            control: control.clone(),
            owner: crate::model::EffectiveOwner::Executor,
            owner_reason: crate::model::OwnerReason::Default,
        }),
        detached: false,
    }));
    control.mark_exited();
    assert!(!supervisor.detached_writer_exited());
    assert_exited(supervisor.try_enqueue_executor_urgent_stop(stop).err().unwrap());
    assert_exited(supervisor.urgent_stop(stop).await.unwrap_err());
    assert_eq!(control.endpoint.stops.current(), 0);
}

#[test]
fn safe_hold_observation_publishes_reason_fault_and_static_repair_text() {
    use crate::safety::FaultCode;

    let cases = [
        (SafeHoldReason::FeetechGoalMismatch, FaultCode::HardwareFault),
        (SafeHoldReason::SessionUncertainState, FaultCode::DriverWriteFailed),
        (SafeHoldReason::ControlPanic, FaultCode::Other),
        (SafeHoldReason::TeardownWhileEnergized, FaultCode::DriverWriteFailed),
        (SafeHoldReason::StartupTimeoutLoser, FaultCode::EnableFailed),
        (SafeHoldReason::HandbackStalled, FaultCode::Other),
        (SafeHoldReason::StartupEnergized, FaultCode::EnableFailed),
        (SafeHoldReason::None, FaultCode::Estop),
    ];
    for (reason, expected_code) in cases {
        let supervisor = ArmSupervisor::new(ArmConfig::default());
        let hold = supervisor.legacy_safe_hold_control();
        hold.mark_active(reason);
        let obs = supervisor.safe_hold_observation().expect("active SAFE-HOLD route");
        let fault = obs.fault.expect("obs.fault populated during SAFE-HOLD");
        assert_eq!(fault.code, expected_code, "reason={reason:?}");
        assert!(!fault.recoverable, "reason={reason:?}");
        assert!(!fault.message.is_truncated(), "reason={reason:?}");
        let msg = fault.message.as_str();
        assert!(msg.contains("SAFE-HOLD Release"), "missing release hint: {msg}");
        assert!(msg.contains("at rest"), "missing rest hint: {msg}");
        assert!(msg.contains("restart"), "missing restart hint: {msg}");
        assert_eq!(obs.faults.as_slice(), &[expected_code], "reason={reason:?}");
    }
}
