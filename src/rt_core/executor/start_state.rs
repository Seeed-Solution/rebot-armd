//! Writer-side commissioning before TIMEOUT restoration or periodic releases.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::{AxisProbe, ProbeFailure, ProbeReport, TorqueReg};
use crate::rt_core::mailbox::MAX_DOF;
use crate::rt_core::writer_monitor::{Phase, WriterProgress};
use crate::SupervisorInner;

use super::StartupGate;

pub(crate) const SURVEY_BUDGET: Duration = Duration::from_millis(250);
pub(crate) const SURVEY_INTERVAL: Duration = Duration::from_secs(1);
/// Extra surveys while torque is proven off on every axis that replied, but a joint
/// still moves or some axes gave no valid reply. A survey that is still unproven after
/// them stays contradictory (SAFE-HOLD).
pub(crate) const SETTLING_RESURVEYS: u8 = 3;
pub(crate) const ARM_SILENT: &str =
    "Arm not powered / bus silent. Check motor power and bus connections.";
pub(crate) const UNQUALIFIED_NOTICE: &str =
    "Motor adapter not tested on hardware; torque state cannot be confirmed";

#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
#[repr(u8)]
pub(crate) enum StartState {
    #[default]
    Unclassified,
    Disarmed,
    Silent,
    Faulted,
    UncertainQualified,
    Energized,
    Contradictory,
}

impl StartState {
    pub(crate) fn from_u8(value: u8) -> Self {
        match value {
            1 => Self::Disarmed,
            2 => Self::Silent,
            3 => Self::Faulted,
            4 => Self::UncertainQualified,
            5 => Self::Energized,
            6 => Self::Contradictory,
            _ => Self::Unclassified,
        }
    }

    pub(crate) fn as_str(self) -> &'static str {
        match self {
            Self::Unclassified => "unclassified",
            Self::Disarmed => "disarmed_confirmed",
            Self::Silent => "silent",
            Self::Faulted => "faulted",
            Self::UncertainQualified => "uncertain_qualified",
            Self::Energized => "energized",
            Self::Contradictory => "contradictory",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Survey {
    pub state: StartState,
    pub hold_mask: u64,
    pub fault: Option<(usize, u8)>,
    pub incomplete_evidence: bool,
    partial: bool,
    /// Every axis proved torque off, but at least one reported motion (for example a
    /// joint still drooping under gravity after a torque-off park).
    settling: bool,
    /// Axes without a valid reply, while every axis that replied proved torque off
    /// without a fault (for example one reply lost on the UART).
    unanswered: u64,
}

fn classify(axes: &[AxisProbe], report: ProbeReport, unqualified: bool) -> Survey {
    let mut survey = Survey {
        state: StartState::Contradictory,
        hold_mask: 0,
        fault: None,
        incomplete_evidence: false,
        partial: false,
        settling: false,
        unanswered: 0,
    };
    let mut answered = 0;
    let mut silent = 0;
    let mut off = 0;
    let mut on = 0;
    let mut unknown = 0;
    for (joint, axis) in axes.iter().enumerate() {
        match *axis {
            AxisProbe::Silent => silent += 1,
            AxisProbe::Unknown => {}
            AxisProbe::Answered {
                torque,
                fault,
                mode,
                ..
            } => {
                answered += 1;
                if let Some(code) = fault {
                    survey.fault.get_or_insert((joint, code));
                }
                match torque {
                    TorqueReg::Off => off += 1,
                    TorqueReg::On => {
                        on += 1;
                        // Eligibility survives an aged survey position. The release
                        // requires a fresh position and can poll to obtain one.
                        if !unqualified && fault.is_none() && mode.is_some() {
                            survey.hold_mask |= 1 << joint;
                        }
                    }
                    TorqueReg::Unknown => unknown += 1,
                }
            }
        }
    }
    let missing = report.unanswered.count_ones() as usize;
    if missing != 0
        && on == 0
        && unknown == 0
        && silent == 0
        && survey.fault.is_none()
        && off == answered
        && answered + missing == axes.len()
        && report.failure.is_none_or(|failure| failure == ProbeFailure::Incomplete)
    {
        survey.unanswered = report.unanswered;
    }
    survey.incomplete_evidence =
        !report.complete || report.failure.is_some() || answered != axes.len() || unknown != 0;
    if !report.complete || report.failure.is_some() {
        // Failed proof cannot license output, even if some slots were written.
        survey.hold_mask = 0;
        return survey;
    }
    let count = axes.len();
    // A1': an attributable On preempts grace even in a partial survey.
    survey.partial = silent != 0 && silent != count && on == 0;
    survey.settling = off == count && report.measured_motion && survey.fault.is_none();
    survey.state = if on != 0 && survey.fault.is_none() && silent == 0 && answered == count {
        StartState::Energized
    } else if on != 0 {
        StartState::Contradictory
    } else if silent == count && report.queried {
        StartState::Silent
    } else if answered == count && survey.fault.is_some() {
        StartState::Faulted
    } else if off == count && !report.measured_motion {
        StartState::Disarmed
    } else if unqualified
        && survey.fault.is_none()
        && (unknown == count || (!report.queried && answered + silent == count))
    {
        StartState::UncertainQualified
    } else {
        StartState::Contradictory
    };
    survey
}

/// Joint farthest outside its resting-pose tolerance, as (joint index, distance rad).
fn farthest_off_rest(positions: &[f32], rest: &[f32], tolerances: &[f32]) -> Option<(usize, f32)> {
    positions
        .iter()
        .zip(rest)
        .zip(tolerances)
        .enumerate()
        .filter_map(|(joint, ((&q, &r), &tol))| {
            let distance = (q - r).abs();
            (q.is_finite() && distance > tol).then_some((joint, distance))
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
}

pub(crate) fn off_rest_warning(joint: usize, distance: f32) -> String {
    format!(
        "J{} is {distance:.2} rad from the resting pose; straighten it by hand (torque is off) or use Park after Enable",
        joint + 1
    )
}

/// A confirmed torque-off start away from the resting pose is a normal start:
/// report the joint so the operator can put the arm back before relying on rest.
pub(super) fn report_off_rest(core: &SupervisorInner, status: &crate::rt_core::safe_hold::SafeHoldControl) {
    let Some(policy) = core.config.resting_pose.as_ref() else { return };
    let Some(rest) = policy.positions.as_deref() else { return };
    let mut states = Vec::with_capacity(core.config.dof);
    let read = core
        .driver
        .as_ref()
        .and_then(|slot| slot.with_ref(|driver| driver.read_cached_joint_states_into(&mut states)))
        .flatten();
    if read.is_none() {
        return;
    }
    let positions: Vec<f32> = states.iter().map(|state| state.position).collect();
    if let Some((joint, distance)) = farthest_off_rest(&positions, rest, &policy.position_tolerances) {
        let warning = off_rest_warning(joint, distance);
        tracing::warn!("Startup: {warning}");
        let _ = status.startup_warning.set(warning);
    }
}

#[cfg(test)]
pub(crate) fn assert_feetech_startup_disarmed(axes: &[AxisProbe], report: ProbeReport) {
    let survey = classify(axes, report, false);
    assert_eq!(survey.state.as_str(), "disarmed_confirmed");
    assert_eq!(survey.hold_mask, 0);
}

pub(super) enum Commissioning {
    Classified(Survey),
    CancelledSilent,
    TimedOut,
}

pub(super) fn commission(
    core: &mut SupervisorInner,
    gate: &StartupGate,
    progress: &WriterProgress,
    mut cancelled: impl FnMut() -> bool,
) -> Commissioning {
    let previously_torqued = core.is_torqued || core.torque_transition.is_some();
    let Some(driver) = core
        .driver
        .as_mut()
        .and_then(crate::supervisor_lock::DriverSlot::as_exclusive_mut)
    else {
        let survey = classify(&[], ProbeReport::PASSIVE, false);
        gate.publish_start_state(survey.state, None);
        return Commissioning::Classified(survey);
    };
    let unqualified = driver.rt_ext().is_some_and(|adapter| adapter.doc_based_unqualified());
    let dof = core.config.dof.min(MAX_DOF);
    let mut axes = [AxisProbe::Unknown; MAX_DOF];
    let mut after_silent = false;
    let mut waiting = false;
    let mut settling_resurveys = 0u8;
    loop {
        progress.enter(Phase::SilentWait);
        let started = Instant::now();
        let deadline = started + SURVEY_BUDGET;
        let report = match driver.rt_ext_mut() {
            Some(adapter) => adapter.startup_probe(deadline, &mut axes[..dof]),
            None => ProbeReport::PASSIVE,
        };
        let mut survey = classify(&axes[..dof], report, unqualified);
        if let Some(adapter) = driver.rt_ext() {
            survey.hold_mask &= adapter.startup_survey_hold_mask();
        }
        if previously_torqued && survey.state == StartState::Silent {
            survey.state = StartState::Contradictory;
        }
        if unqualified {
            debug_assert_eq!(survey.hold_mask, 0);
        }
        let defer_settling = (survey.settling || survey.unanswered != 0)
            && settling_resurveys < SETTLING_RESURVEYS;
        let defer_partial = (after_silent && survey.partial) || defer_settling;
        let interrupted = progress.tripped() || gate.is_timed_out();
        // The caller can time out independently of the writer. A completed
        // unsafe survey still governs the writer's output after that race.
        if matches!(survey.state, StartState::Energized | StartState::Contradictory)
            && (!defer_partial || interrupted)
        {
            gate.publish_start_state(survey.state, survey.fault);
            return Commissioning::Classified(survey);
        }
        if interrupted {
            return Commissioning::TimedOut;
        }
        if survey.state == StartState::Silent && cancelled() {
            gate.publish_start_state(StartState::Silent, None);
            return Commissioning::CancelledSilent;
        }
        if survey.state != StartState::Silent && !defer_partial {
            if waiting && !gate.resume_startup() {
                return Commissioning::TimedOut;
            }
            gate.publish_start_state(survey.state, survey.fault);
            return Commissioning::Classified(survey);
        }
        if defer_settling {
            settling_resurveys += 1;
            if survey.unanswered != 0 {
                let joints: Vec<usize> =
                    (0..dof).filter(|axis| survey.unanswered & (1 << axis) != 0).map(|axis| axis + 1).collect();
                tracing::warn!(
                    "Startup survey: no valid reply from joints {joints:?}, torque is off on every joint that replied; surveying again ({settling_resurveys}/{SETTLING_RESURVEYS})"
                );
            } else {
                tracing::warn!(
                    "Startup survey: torque is off on every joint but a joint is still moving; surveying again ({settling_resurveys}/{SETTLING_RESURVEYS})"
                );
            }
        } else {
            after_silent = survey.state == StartState::Silent;
        }
        waiting = true;
        progress.enter(Phase::SilentDelay);
        gate.publish_start_state(
            if defer_settling { StartState::Unclassified } else { StartState::Silent },
            None,
        );
        let next_survey = started + SURVEY_INTERVAL;
        if !gate.extend_silent_deadline(next_survey) {
            return Commissioning::TimedOut;
        }
        while let Some(remaining) = next_survey.checked_duration_since(Instant::now()) {
            if progress.tripped() {
                return Commissioning::TimedOut;
            }
            if cancelled() && after_silent {
                return Commissioning::CancelledSilent;
            }
            std::thread::park_timeout(remaining.min(Duration::from_millis(20)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn feetech_qualification_is_shared_by_owner_status_and_observation() {
        use crate::api::rest::get_owner_status;
        use crate::model::{ArmConfig, SafeHoldReason};
        use axum::extract::State;
        use std::sync::Arc;

        for admitted in [false, true] {
            let supervisor = Arc::new(crate::ArmSupervisor::new_with_feetech_qualification(
                ArmConfig::default(),
                admitted,
            ));
            let status = get_owner_status(State(supervisor.clone())).await.0;
            assert_eq!(status.feetech_qualification, admitted);
            assert_eq!(supervisor.get_observation().await.feetech_qualification, admitted);

            supervisor
                .legacy_safe_hold_control()
                .mark_active(SafeHoldReason::StartupEnergized);
            let obs = supervisor.safe_hold_observation().expect("active SAFE-HOLD route");
            assert_eq!(obs.safety_state, crate::safety::SafetyState::EStop);
            assert_eq!(obs.feetech_qualification, admitted);
            let obs = supervisor.observation().await.expect("SAFE-HOLD observation");
            assert_eq!(obs.feetech_qualification, admitted);
        }
    }

    #[tokio::test]
    async fn feetech_qualification_survives_owner_failure_before_first_snapshot() {
        use crate::api::rest::get_owner_status;
        use axum::extract::State;
        use std::sync::Arc;

        for admitted in [false, true] {
            let supervisor = Arc::new(crate::ArmSupervisor::new_with_feetech_qualification(
                crate::model::ArmConfig::default(),
                admitted,
            ));
            supervisor.force_owner_failed_for_mock_test().await.unwrap();
            assert!(supervisor.hub().latest().is_none());
            assert!(supervisor.observation().await.is_err());

            let status = get_owner_status(State(Arc::clone(&supervisor))).await.0;
            assert_eq!(status.owner_state, "failed");
            assert_eq!(status.feetech_qualification, admitted);
            let obs = supervisor.get_observation().await;
            assert_eq!(obs.feetech_qualification, status.feetech_qualification);
        }
    }

    #[tokio::test]
    async fn owner_status_keeps_unqualified_notice_through_every_start_state() {
        use crate::api::rest::get_owner_status;
        use axum::extract::State;
        use std::sync::Arc;

        let supervisor = Arc::new(crate::ArmSupervisor::new(crate::model::ArmConfig::default()));
        let startup = supervisor.legacy_safe_hold_control();
        assert_eq!(get_owner_status(State(supervisor.clone())).await.0.startup_notice, None);
        startup.set_startup_unqualified();
        for state in [
            StartState::Unclassified,
            StartState::Disarmed,
            StartState::Silent,
            StartState::Faulted,
            StartState::UncertainQualified,
            StartState::Energized,
            StartState::Contradictory,
        ] {
            startup.publish_start_state(state, None);
            let status = get_owner_status(State(supervisor.clone())).await.0;
            assert_eq!(status.start_state, state.as_str());
            assert_eq!(status.startup_notice, Some(UNQUALIFIED_NOTICE), "{state:?}");
        }
    }

    #[test]
    fn partial_survey_with_on_is_never_deferred() {
        let report = ProbeReport {
            queried: true,
            ..ProbeReport::PASSIVE
        };
        let axis = |torque| AxisProbe::Answered {
            torque,
            fault: None,
            mode: None,
            position_fresh: true,
            at: Instant::now(),
        };
        let off = classify(&[axis(TorqueReg::Off), AxisProbe::Silent], report, false);
        assert!(off.partial);
        let unknown = classify(&[AxisProbe::Unknown, AxisProbe::Silent], report, false);
        assert!(unknown.partial);
        assert_eq!(unknown.state, StartState::Contradictory);
        let on = classify(&[axis(TorqueReg::On), AxisProbe::Silent], report, false);
        assert!(!on.partial);
        assert_eq!(on.state, StartState::Contradictory);
        assert_eq!(on.hold_mask, 0);
    }

    #[test]
    fn quiet_passive_bus_requires_documentation_based_qualification() {
        let axes = [AxisProbe::Silent; 2];
        assert_eq!(classify(&axes, ProbeReport::PASSIVE, true).state,
            StartState::UncertainQualified);
        assert_eq!(classify(&axes, ProbeReport::PASSIVE, false).state,
            StartState::Contradictory);
    }

    #[test]
    fn unknown_torque_requires_documentation_based_qualification() {
        let axis = AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            fault: None,
            mode: None,
            position_fresh: true,
            at: Instant::now(),
        };
        let qualified = classify(&[axis; 2], ProbeReport::PASSIVE, false);
        let documentation = classify(&[axis; 2], ProbeReport::PASSIVE, true);
        let uncovered = classify(&[axis, AxisProbe::Unknown], ProbeReport::PASSIVE, true);
        assert_eq!(qualified.state, StartState::Contradictory);
        assert_eq!(documentation.state, StartState::UncertainQualified);
        assert_eq!(uncovered.state, StartState::Contradictory);
        assert_eq!(qualified.hold_mask | documentation.hold_mask | uncovered.hold_mask, 0);
    }

    #[test]
    fn fashionstar_unqualified_adapter_classifies_uncertain_with_zero_hold_mask() {
        use crate::driver::rt_contract::RtDriverExt;
        use crate::driver::FashionStarArmDriver;
        use crate::transport::{MockTransport, TransportError};

        fn noop_read(_: &mut MockTransport, _: &mut [u8]) -> Result<usize, TransportError> {
            Ok(0)
        }
        fn noop_write(_: &mut MockTransport, buf: &[u8]) -> Result<usize, TransportError> {
            Ok(buf.len())
        }
        fn noop_recover(_: &mut MockTransport) -> Result<bool, TransportError> {
            Ok(true)
        }

        let driver = FashionStarArmDriver::new(MockTransport::new(), vec![1, 2, 3, 4, 5, 6])
            .with_bounded_serial_io(noop_read, noop_write, noop_recover);
        assert!(driver.doc_based_unqualified());
        assert_eq!(crate::rt_core::executor::executor_admission(&driver), Ok(()));

        let axis = AxisProbe::Answered {
            torque: TorqueReg::Unknown,
            fault: None,
            mode: None,
            position_fresh: false,
            at: Instant::now(),
        };
        let queried = ProbeReport {
            queried: true,
            ..ProbeReport::PASSIVE
        };
        let survey = classify(&[axis; 6], queried, driver.doc_based_unqualified());
        assert_eq!(survey.state, StartState::UncertainQualified);
        assert_eq!(survey.hold_mask, 0);

        let silent = classify(&[AxisProbe::Silent; 6], queried, driver.doc_based_unqualified());
        assert_eq!(silent.state, StartState::Silent);
        assert_eq!(silent.hold_mask, 0);
    }
}
