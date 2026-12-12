//! Macro child freshness and compliant-descent admission checks.
use super::*;

/// Shared parent liveness, authority, deadline, child sequence, quiescence and start freshness.
pub(super) fn precheck_macro_child(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    spec: &ChildSpec,
    start: &[f32],
    hold_j7: Option<usize>,
) -> Result<u64, ActionRefusal> {
    let id = spec.ticket.parent.0;
    if id == 0 || id != stamp.parent_generation {
        return Err(ActionRefusal::new("PARENT_REPLACED"));
    }
    let Some(run) = inner
        .macro_run
        .as_ref()
        .filter(|m| m.id == id && inner.macro_alive(id))
    else {
        return Err(ActionRefusal::new("PARENT_REPLACED"));
    };
    check_macro_parent_authority(run, stamp)?;
    if run.deadline.is_some_and(|d| ctx.now > d) {
        return Err(ActionRefusal::new("DEADLINE_EXPIRED"));
    }
    let Some(expected_seq) = run.next_child_seq() else {
        return Err(ActionRefusal::new("PLAN_STALE"));
    };
    if spec.ticket.child_seq != expected_seq {
        return Err(ActionRefusal::new("PLAN_STALE"));
    }
    if inner.macro_child_running(id) {
        return Err(ActionRefusal::new("MOTION_BUSY"));
    }
    if !SupervisorInner::start_matches(start, &inner.commanded_positions, hold_j7) {
        return Err(ActionRefusal::new("PLAN_STALE"));
    }
    Ok(id)
}

pub(super) fn check_compliant_descent_guard(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    spec: &ChildSpec,
    cert: Option<&crate::chain::ReturnCertificate>,
    has_approach: bool,
) -> Result<(), CommitRefusal> {
    if cert.is_some_and(|c| c.end_point_floor_allowance.is_some()) {
        let guarded = spec.contact.is_some_and(|g| {
            [1, 2]
                .iter()
                .all(|&i| g.max_residual_nm[i].is_finite() && g.max_residual_nm[i] > 0.0)
        });
        if !guarded
            || has_approach
            || stamp.grasp_setup_revision != Some(inner.grasp_setup_revision)
        {
            return Err(CommitRefusal::code("PLAN_STALE"));
        }
    }
    Ok(())
}

/// Off-thread helper: stage a prepared gripper macro child into a [`PlanSlot`].
#[allow(clippy::too_many_arguments)]
pub fn prepare_child_gripper_slot(
    start: &[f32],
    command: GripperCommand,
    fraction: Option<f64>,
    grasp: bool,
    speed: f64,
    timeout_s: Option<f64>,
    max_budget_s: Option<f64>,
    extend_pos_force_close_timeout: bool,
    child: ChildSpec,
    learn: StagedLearn,
) -> Result<PlanSlot, &'static str> {
    let request = GripperRequest { command, fraction, grasp, speed, timeout_s, tag: None };
    prepare_child_gripper_slot_with_torque(start, &request, None, max_budget_s, extend_pos_force_close_timeout, child, learn)
}

pub(crate) fn prepare_child_gripper_slot_with_torque(
    start: &[f32],
    request: &GripperRequest,
    close_torque_nm: Option<f32>,
    max_budget_s: Option<f64>,
    extend_pos_force_close_timeout: bool,
    child: ChildSpec,
    learn: StagedLearn,
) -> Result<PlanSlot, &'static str> {
    let dof = start.len();
    if dof == 0 || dof > MAX_DOF {
        return Err("INVALID_COMMAND");
    }
    let mut s = [0.0f32; MAX_DOF];
    s[..dof].copy_from_slice(start);
    let mut slot = PlanSlot::default();
    slot.set(Primitive::Action(StagedAction::Gripper {
        learn,
        child: Some(child),
        dof: dof as u8,
        start: s,
        command: request.command.into(),
        fraction: request.fraction,
        grasp: request.grasp,
        close_torque_nm,
        speed: request.speed,
        timeout_s: request.timeout_s,
        max_budget_s,
        extend_pos_force_close_timeout,
        speed_scale: None,
    }));
    Ok(slot)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compliant_child_requires_contact_setup_revision_and_no_approach_leg() {
        let inner = SupervisorInner::new(ArmConfig::rebot_dm());
        let mut stamp = ActionSnapshot::from_inner(
            &inner,
            inner.current_admission_stamp(),
            Instant::now() + Duration::from_secs(1),
        )
        .stamp;
        stamp.grasp_setup_revision = Some(inner.grasp_setup_revision);
        let mut cert =
            crate::chain::ReturnCertificate::empty(crate::chain::CertCurveKind::Linear, 0, 0, 7);
        cert.end_point_floor_allowance =
            crate::chain::EndPointFloorAllowance::new([[0.105, 0.0, 0.0]; 3], 0.005);
        let spec = ChildSpec {
            ticket: ChildTicket {
                parent: ActionId(1),
                child_seq: 1,
            },
            timeout_s: 1.0,
            timeout_code: "TIMEOUT",
            contact: Some(crate::macro_action::ContactGuard {
                max_residual_nm: [1.5; MAX_DOF],
                stop_code: None,
            }),
        };
        assert!(check_compliant_descent_guard(&inner, &stamp, &spec, Some(&cert), false).is_ok());
        assert!(check_compliant_descent_guard(&inner, &stamp, &spec, Some(&cert), true).is_err());
        let mut unguarded = spec;
        unguarded.contact = None;
        assert!(
            check_compliant_descent_guard(&inner, &stamp, &unguarded, Some(&cert), false).is_err()
        );
        stamp.grasp_setup_revision = None;
        assert!(check_compliant_descent_guard(&inner, &stamp, &spec, Some(&cert), false).is_err());
    }

    #[test]
    fn refused_close_preserves_admission_guard_and_trajectory_for_both_owners() {
        let mut inner = SupervisorInner::new(ArmConfig::rebot_dm());
        inner.lease_enabled = false;
        let enable = inner.current_admission_stamp();
        SupervisorInner::enable_torque(inner.check_admission(enable).unwrap()).unwrap();
        inner.tick(0.02);
        let id = inner.begin_action("grasp", None);
        inner.macro_run = Some(MacroRun::new(id, inner.safety.epoch_id(), inner.current_admission_stamp()));
        let guard = Some(crate::macro_action::ContactGuard {
            max_residual_nm: [1.5; MAX_DOF],
            stop_code: None,
        });
        inner.guard_next_macro_child(id, guard);
        let previous = Some(crate::driver::PosForceIntentStamp {
            stop_gen: 7, estop_epoch: 11, lease_gen: 13,
        });
        inner.j7_admitted_stamp = previous;
        let spec = ChildSpec {
            ticket: ChildTicket { parent: ActionId(id), child_seq: 1 },
            timeout_s: 1.0,
            timeout_code: "TIMEOUT",
            contact: None,
        };
        let targets = inner.target_positions.clone();
        let start = inner.commanded_positions.clone();
        let stamp = ActionSnapshot::from_inner(
            &inner, inner.current_admission_stamp(), Instant::now() + Duration::from_secs(10),
        ).stamp;
        let ctx = OwnerCheckCtx::for_legacy(&inner);
        let (mut writer, mut reader) = crate::rt_core::broker::plan_slots(1, PlanSlot::default);
        for (command, grasp, cap, budget, stale) in [
            (GripperCommand::Close, true, 0.01, None, false),
            (GripperCommand::Close, true, 1.1, None, false),
            (GripperCommand::Close, true, f32::NAN, None, false),
            (GripperCommand::Open, true, 0.4, None, false),
            (GripperCommand::Close, false, 0.4, None, false),
            (GripperCommand::Close, true, 0.3, Some(0.0), false),
            (GripperCommand::Close, true, 0.3, None, true),
        ] {
            inner.rt_j7_pf_gate = Some(crate::supervisor::J7PosForceGate {
                stale, freeze_pos: None,
            });
            let request = GripperRequest {
                command, fraction: None, grasp, speed: 0.3, timeout_s: None, tag: None,
            };
            let handle = writer.stage(|slot| {
                *slot = prepare_child_gripper_slot_with_torque(
                    &start, &request, Some(cap), budget, false, spec, StagedLearn::Opening,
                ).unwrap();
            }).unwrap();
            for payload in [
                MacroChildPayload::LegacyGripper {
                    spec, start: start.clone(), request, close_torque_nm: Some(cap),
                    learn: LearnMode::Opening, max_budget_s: budget, extend_pos_force_close_timeout: false,
                },
                MacroChildPayload::Slot(reader.pin(handle).unwrap()),
            ] {
                let result = install_macro_child(&mut inner, &stamp, &ctx, false, payload);
                if stale {
                    assert!(matches!(result, Err(ArmError::RejectedStatic { code: "J7_FEEDBACK_STALE", .. })));
                } else {
                    assert!(matches!(result, Err(ArmError::Motion(MotionError::InvalidCommand(_)))));
                }
                assert_eq!(inner.j7_admitted_stamp, previous);
                assert_eq!(inner.macro_run.as_ref().unwrap().next_guard, guard);
                assert_eq!(inner.macro_run.as_ref().unwrap().children, 0);
                assert!(inner.active_trajectory.is_none());
                assert_eq!(inner.target_positions, targets);
                inner.preflight_admission(stamp.admission).unwrap();
            }
            assert!(reader.retire(handle));
        }
    }
}
