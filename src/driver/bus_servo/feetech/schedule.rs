//! Feetech release allocation and bounded Line exchanges.

use std::time::{Duration, Instant};

use crate::driver::rt_contract::ReleaseSchedule;
use crate::transport::{BoundedIoError, Transport};

use super::codec::write_sync_read_slice;
use super::line::{Line, MAX_PACKET};
use super::line_shapes::{
    ClosureOutcome, ExchangeClosure, LineTxOutcome, PumpBudget, TxRequest, WriteClosure,
};
use super::line_types::{FenceSources, RxSinkBuf, Tx, TxClass, TxFence};
use super::table::{INST_SYNC_WRITE, REG_PRESENT_POSITION, REG_TORQUE_ENABLE};
#[cfg(test)]
use super::table::REG_GOAL_POSITION;

// Fixed odd groups revisit every 80 ms: nominal oldest ancillary ages at closure
// are 95.5 ms, 175.5 ms after one omission and 255.5 ms after two (late-goal quarantine).
// At a 33.341 ms vision period, each served tick advances the phase by 6.659 ms.
// A 3.9 ms late span was exposed for roughly 17 of 29 seconds in the model.
// At exact 25/50 fps the stable phase can align with every served tick.
const INTAKE_TIME: Duration = Duration::from_micros(500);
const INTAKE_PROBES: u16 = 4;
const READ_PROBES: u16 = 17;
// A split echo can use a poll and a bounded read before the final wire
// settle wait and empty probe. Keep all probes inside the write cutoff.
const WRITE_PROBES: u16 = 6;
pub(super) const READ_WINDOW: Duration = Duration::from_millis(15);
const AUTH_POSITIVE: Duration = Duration::from_micros(9500);
const AUTH_CLEAN: Duration = Duration::from_millis(10);
const GOAL_FROM_QUERY: Duration = Duration::from_micros(14500);
const GOAL_FROM_TICK: Duration = Duration::from_millis(14);
const TICK_IO: Duration = Duration::from_millis(18);
const WRITE_SYSCALL: Duration = Duration::from_micros(2500);
const WRITE_TAIL: Duration = Duration::from_micros(1500);
const CLOSE_RESERVE: Duration = Duration::from_micros(500);

/// Duration of one served trajectory increment once A2b activates ordinary output.
pub(super) const SERVED_PERIOD: Duration = Duration::from_millis(40);
pub(super) const FIRST_PROOF_WAIT: Duration = SERVED_PERIOD.saturating_mul(2);

#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub(super) enum Lane {
    Ordinary,
    Ancillary,
    Transition,
}

#[derive(Default)]
pub(super) struct Schedule {
    release: Option<ReleaseSchedule>,
    staged: bool,
    last_claim: Option<u64>,
    enabled: bool,
}

impl Schedule {
    pub(super) fn stage(&mut self, release: Option<ReleaseSchedule>) {
        self.enabled |= release.is_some();
        self.staged =
            release.is_some_and(|next| self.release.is_none_or(|prior| next.index >= prior.index));
        self.release = match (self.release, release) {
            (Some(prior), Some(mut next)) if prior.index == next.index => {
                next.scheduled_at = prior.scheduled_at.min(next.scheduled_at);
                next.cutoff = prior.cutoff.min(next.cutoff);
                Some(next)
            }
            (_, Some(next)) if self.staged => Some(next),
            (prior, _) => prior,
        };
    }

    pub(super) fn enabled(&self) -> bool {
        self.enabled
    }

    pub(super) fn staged_index(&self) -> Option<u64> {
        self.release.filter(|_| self.staged).map(|release| release.index)
    }

    pub(super) fn last_index(&self) -> Option<u64> {
        self.enabled.then(|| {
            self.release
                .map_or(0, |release| release.index)
                .max(self.last_claim.unwrap_or(0))
        })
    }

    pub(super) fn claim(&mut self, now: Instant, lane: Lane) -> Option<Slot> {
        let release = self.release?;
        let cutoff = release.cutoff.min(release.scheduled_at + TICK_IO);
        if !self.staged
            || now < release.scheduled_at
            || now >= cutoff
            || self.last_claim.is_some_and(|last| release.index <= last)
            || match lane {
                Lane::Ordinary => release.index % 2 != 0,
                Lane::Ancillary => release.index % 2 != 1,
                Lane::Transition => false,
            }
        {
            return None;
        }
        self.last_claim = Some(release.index);
        Some(Slot {
            index: release.index,
            scheduled_at: release.scheduled_at,
            cutoff,
            lane,
        })
    }
}

#[must_use]
pub(super) struct Slot {
    pub(super) index: u64,
    scheduled_at: Instant,
    pub(super) cutoff: Instant,
    lane: Lane,
}

#[derive(Clone, Copy)]
struct ReadSpec {
    class: TxClass,
    register: u8,
    length: u8,
    positive_window: Option<Duration>,
}

impl ReadSpec {
    const fn new(class: TxClass, register: u8, length: u8) -> Self {
        Self {
            class,
            register,
            length,
            positive_window: None,
        }
    }
}

const AUTH: ReadSpec = ReadSpec {
    positive_window: Some(AUTH_POSITIVE),
    ..ReadSpec::new(TxClass::AuthorityRead, REG_TORQUE_ENABLE, 1)
};
const POSE: ReadSpec = ReadSpec::new(TxClass::PoseRead, REG_PRESENT_POSITION, 2);
const ANCILLARY: ReadSpec = ReadSpec::new(TxClass::AncillaryRead, REG_PRESENT_POSITION, 8);

pub(super) struct ReadResult {
    pub(super) tx: LineTxOutcome,
    pub(super) closure: Option<ExchangeClosure>,
    pub(super) frames: RxSinkBuf,
    pub(super) error: Option<BoundedIoError>,
}

impl ReadResult {
    pub(super) fn complete(&self) -> bool {
        self.error.is_none()
            && !self.tx.overran_deadline
            && self
                .closure
                .is_some_and(|closure| closure.outcome == ClosureOutcome::CleanComplete)
    }
}

pub(super) struct WriteResult {
    pub(super) tx: LineTxOutcome,
    pub(super) closure: Option<WriteClosure>,
    pub(super) error: Option<BoundedIoError>,
}

#[cfg(test)]
#[derive(Default)]
pub(super) struct OrdinaryResult {
    pub(super) authority: Option<ReadResult>,
    pub(super) pose: Option<ReadResult>,
    pub(super) goal: Option<WriteResult>,
}

pub(super) struct Goal<'a> {
    pub(super) class: TxClass,
    pub(super) packet: &'a [u8],
    pub(super) fence: TxFence,
}

impl Slot {
    pub(super) fn intake<T: Transport>(
        &self,
        line: &mut Line<T>,
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> bool {
        let mut frames = RxSinkBuf::new(line.clock_now());
        let clock = line.clock_handle();
        line.pump_bounded(
            PumpBudget {
                max_probes: INTAKE_PROBES,
                deadline: fence
                    .authority_deadline
                    .unwrap_or(self.cutoff)
                    .min(self.cutoff)
                    .min(line.clock_now() + INTAKE_TIME),
                allow_bounded_wait: false,
            },
            &mut frames,
            &mut || {
                sources.check(
                    TxClass::Read,
                    fence,
                    clock
                        .as_ref()
                        .map_or_else(Instant::now, |clock| clock.now()),
                    false,
                )
            },
        )
        .is_ok_and(|out| out.saw_empty && !out.saw_surplus && !out.fenced)
            && !line.is_quarantined()
    }

    fn read<T: Transport>(
        &self,
        line: &mut Line<T>,
        spec: ReadSpec,
        ids: &[u8],
        start_deadline: Instant,
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> Option<ReadResult> {
        let cutoff = fence
            .authority_deadline
            .unwrap_or(self.cutoff)
            .min(self.cutoff);
        let start_deadline = start_deadline.min(cutoff);
        let mut packet = [0; MAX_PACKET];
        let len = write_sync_read_slice(ids, spec.register, spec.length, &mut packet).ok()?;
        let now = line.clock_now();
        if start_deadline.saturating_duration_since(now)
            <= line.transport().tx_wire_budget(len) + CLOSE_RESERVE
        {
            return None;
        }
        let tx = line.tx_exchange(
            TxRequest {
                class: spec.class,
                expect_reply: true,
                tx_deadline: (now + WRITE_SYSCALL).min(cutoff),
                close_deadline: Some(cutoff),
                positive_window: spec.positive_window,
                reply_window: Some(READ_WINDOW),
                min_close_reserve: CLOSE_RESERVE,
            },
            &packet[..len],
            &with_deadline(*fence, start_deadline),
            sources,
        );
        let mut frames = RxSinkBuf::new(line.clock_now());
        let (closure, error) = if matches!(tx.tx, Tx::Proven { .. }) && !tx.overran_closure {
            let clock = line.clock_handle();
            let pumped = line.pump_bounded(
                PumpBudget {
                    max_probes: READ_PROBES,
                    deadline: cutoff,
                    allow_bounded_wait: true,
                },
                &mut frames,
                &mut || {
                    sources.check(
                        spec.class,
                        fence,
                        clock
                            .as_ref()
                            .map_or_else(Instant::now, |clock| clock.now()),
                        false,
                    )
                },
            );
            (Some(line.close_exchange(Some(cutoff))), pumped.err())
        } else {
            (None, None)
        };
        Some(ReadResult {
            tx,
            closure,
            frames,
            error,
        })
    }

    pub(super) fn write<T: Transport>(
        &self,
        line: &mut Line<T>,
        goal: Goal<'_>,
        start_deadline: Instant,
        sources: &FenceSources<'_>,
    ) -> Option<WriteResult> {
        let now = line.clock_now();
        let cutoff = goal.fence.authority_deadline.unwrap_or(self.cutoff).min(self.cutoff);
        if now >= start_deadline || now + WRITE_SYSCALL + WRITE_TAIL > cutoff {
            return None;
        }
        let tx = line.tx_exchange(
            TxRequest {
                class: goal.class,
                expect_reply: false,
                tx_deadline: now + WRITE_SYSCALL,
                close_deadline: Some(cutoff),
                positive_window: None,
                reply_window: None,
                min_close_reserve: WRITE_TAIL,
            },
            goal.packet,
            &with_deadline(goal.fence, start_deadline),
            sources,
        );
        let (closure, error) = if matches!(tx.tx, Tx::Proven { .. }) {
            let pumped = (!tx.overran_closure).then(|| {
                line.pump_bounded(
                    PumpBudget {
                        max_probes: WRITE_PROBES,
                        deadline: cutoff,
                        allow_bounded_wait: true,
                    },
                    &mut RxSinkBuf::new(line.clock_now()),
                    &mut || true,
                )
            });
            (
                Some(line.close_write(Some(cutoff))),
                pumped.and_then(Result::err),
            )
        } else {
            (None, None)
        };
        Some(WriteResult { tx, closure, error })
    }

    pub(super) fn authority<T: Transport>(
        &self,
        line: &mut Line<T>,
        ids: &[u8],
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> Option<ReadResult> {
        if self.lane != Lane::Ordinary || fence.expected_stop_stamp.is_none()
            || !fence.check_estop_pending || !self.intake(line, sources, fence)
        {
            return None;
        }
        self.read(line, AUTH, ids, self.cutoff, sources, fence)
    }

    pub(super) fn pose<T: Transport>(
        &self,
        line: &mut Line<T>,
        ids: &[u8],
        goal_start: Option<Instant>,
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> Option<ReadResult> {
        self.read(line, POSE, ids, goal_start.unwrap_or(self.cutoff), sources, fence)
    }

    pub(super) fn goal_start(&self, authority: &ReadResult) -> Option<Instant> {
        let closure = authority.closure.filter(|_| authority.complete())?;
        let query_started = authority.tx.started_at;
        if closure.closed_at > query_started + AUTH_CLEAN {
            return None;
        }
        Some((query_started + GOAL_FROM_QUERY)
            .min(self.scheduled_at + GOAL_FROM_TICK)
            .min(self.cutoff - (WRITE_SYSCALL + WRITE_TAIL)))
    }

    #[cfg(test)]
    /// A positive decision is local to one consumed slot. A2b owns evidence and safety policy.
    pub(super) fn ordinary<'a, T: Transport>(
        self,
        line: &mut Line<T>,
        ids: &[u8],
        sources: &FenceSources<'_>,
        fence: &TxFence,
        check_authority: impl FnOnce(&ReadResult) -> bool,
        decide_goal: impl FnOnce(&ReadResult) -> Option<Goal<'a>>,
    ) -> OrdinaryResult {
        let mut result = OrdinaryResult::default();
        result.authority = self.authority(line, ids, sources, fence);
        let Some(authority) = &result.authority else {
            return result;
        };
        let policy_passed = check_authority(authority);
        let Some(closure) = authority.closure else {
            return result;
        };
        if authority.tx.overran_deadline
            || matches!(
                closure.outcome,
                ClosureOutcome::Quarantined(_) | ClosureOutcome::NoActiveExchange
            )
        {
            return result;
        }
        let query_started = authority.tx.started_at;
        let goal_start = (query_started + GOAL_FROM_QUERY)
            .min(self.scheduled_at + GOAL_FROM_TICK)
            .min(self.cutoff - (WRITE_SYSCALL + WRITE_TAIL));
        let grant = policy_passed
            && authority.complete()
            && closure.closed_at <= query_started + AUTH_CLEAN;
        let pose_start = if grant { goal_start } else { self.cutoff };
        if line.clock_now() + CLOSE_RESERVE >= pose_start {
            return result;
        }
        result.pose = self.pose(line, ids, grant.then_some(goal_start), sources, fence);
        if let Some(pose) = &result.pose {
            let decision = decide_goal(pose);
            if let Some(mut goal) = decision.filter(|goal| {
                grant && pose.complete() && goal_matches(goal, ids) && line.clock_now() < goal_start
            }) {
                if let Some(fence) = combine_fences(*fence, goal.fence) {
                    goal.fence = fence;
                    result.goal = self.write(line, goal, goal_start, sources);
                }
            }
        }
        result
    }

    pub(super) fn maintenance_read<T: Transport>(
        &self,
        line: &mut Line<T>,
        ids: &[u8],
        torque_length: Option<u8>,
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> Option<ReadResult> {
        if self.lane != Lane::Transition || !self.intake(line, sources, fence) {
            return None;
        }
        let spec = torque_length.map_or(POSE, |len| ReadSpec::new(TxClass::TorqueRead, REG_TORQUE_ENABLE, len));
        self.read(line, spec, ids, self.cutoff, sources, fence)
    }

    pub(super) fn ancillary_group<T: Transport>(
        &self, line: &mut Line<T>, ids: &[u8], sources: &FenceSources<'_>, fence: &TxFence,
    ) -> Option<ReadResult> {
        if self.lane != Lane::Transition || !self.intake(line, sources, fence) {
            return None;
        }
        self.read(line, ANCILLARY, ids, self.cutoff, sources, fence)
    }

    pub(super) fn ancillary<T: Transport>(
        self,
        line: &mut Line<T>,
        ids: &[u8],
        sources: &FenceSources<'_>,
        fence: &TxFence,
    ) -> Option<ReadResult> {
        if !matches!(self.lane, Lane::Ancillary | Lane::Transition) || !self.intake(line, sources, fence) {
            return None;
        }
        let group = ((self.index / 2) % 2) as usize;
        let start = group * 3;
        self.read(
            line,
            ANCILLARY,
            ids.get(start..ids.len().min(start + 3))?,
            self.cutoff,
            sources,
            fence,
        )
    }
}

fn with_deadline(mut fence: TxFence, deadline: Instant) -> TxFence {
    fence.authority_deadline = Some(
        fence
            .authority_deadline
            .map_or(deadline, |at| at.min(deadline)),
    );
    fence
}

#[cfg(test)]
fn combine_fences(read: TxFence, write: TxFence) -> Option<TxFence> {
    fn merge<T: Copy + Eq>(a: Option<T>, b: Option<T>) -> Option<Option<T>> {
        match (a, b) {
            (Some(a), Some(b)) if a != b => None,
            (a, b) => Some(a.or(b)),
        }
    }
    Some(TxFence {
        expected_stop_stamp: merge(read.expected_stop_stamp, write.expected_stop_stamp)?,
        expected_lease_gen: merge(read.expected_lease_gen, write.expected_lease_gen)?,
        check_aborted: read.check_aborted || write.check_aborted,
        check_estop_pending: read.check_estop_pending || write.check_estop_pending,
        authority_deadline: read
            .authority_deadline
            .into_iter()
            .chain(write.authority_deadline)
            .min(),
    })
}

#[cfg(test)]
fn goal_matches(goal: &Goal<'_>, ids: &[u8]) -> bool {
    if !matches!(goal.class, TxClass::Motion | TxClass::Hold) {
        return false;
    }
    let [_, _, _, _, INST_SYNC_WRITE, REG_GOAL_POSITION, 2, entries @ .., _] = goal.packet else {
        return false;
    };
    let mut seen = 0_u8;
    for entry in entries.chunks_exact(3) {
        let Some(axis) = ids.iter().position(|&id| id == entry[0]) else {
            return false;
        };
        let bit = 1 << axis;
        if seen & bit != 0 {
            return false;
        }
        seen |= bit;
    }
    entries.len() == ids.len() * 3
}

#[cfg(test)]
mod tests;

mod transition;
mod rest;
pub(super) use rest::disable_packet;
