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
}
