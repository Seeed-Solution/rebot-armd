//! Async policy runner, prepared policy pipeline, and supervisor `PolicyRun` state.

use super::manifest;
#[cfg(not(target_arch = "wasm32"))]
use super::qualification;
use super::release_gate;

mod chunk_ring;
mod commit_gate;
#[cfg(not(target_arch = "wasm32"))]
mod executor_gate;
#[cfg(not(target_arch = "wasm32"))]
mod executor_loop;
mod legacy_loop;
mod prepared;
mod residual;
mod types;

pub use chunk_ring::{
    ChunkFreshnessLimits, ChunkRunContext, ChunkSource, CommitGateDecision, CommitGateParams,
};
pub use commit_gate::{InferenceTicket, TicketVerificationContext, TicketViolation};
pub(crate) use commit_gate::verify_embedding_release_gate;
#[cfg(not(target_arch = "wasm32"))]
pub use executor_gate::ExecutorPolicyRunParams;
#[cfg(not(target_arch = "wasm32"))]
pub use executor_loop::spawn_executor_policy_runner;
pub use legacy_loop::spawn_policy_runner;
pub use prepared::{prepare_policy, prepare_policy_from_snapshot, PreparedPolicy};
pub use types::{
    compute_policy_deadline, max_cached_chunk_source_age_ms, max_policy_input_age_ms,
    parse_policy_start_request, period_us_for_fps, validate_policy_fps, warmup_error_to_arm_error,
    PolicyAuthorization, PolicyMode, PolicyRun, PolicyRunStart, PolicyStartRequest,
    PolicyStepStats, RtGateBinding, SpeedGateReport, WarmupInferUs, DEFAULT_MAX_FIRST_STEP_RAD,
    DEFAULT_POLICY_FPS, MAX_POLICY_FPS, MAX_POLICY_INPUT_AGE_MS, MAX_POLICY_SECONDS,
    MIN_LIVE_POLICY_FPS, MIN_POLICY_FPS, MIN_POLICY_INPUT_AGE_MS, POLICY_STATS_RING,
    SPEED_GATE_PERIOD_FRACTION, WARMUP_INFERENCES, WARMUP_MAX_TOTAL,
};

#[cfg(test)]
use commit_gate::{evaluate_final_commit_gate, FinalCommitGateOutcome};
#[cfg(all(test, not(target_arch = "wasm32")))]
use executor_gate::{executor_commit_gate, ExecutorCommitOutcome};
#[cfg(test)]
use super::manifest::{
    validate_chunking_horizon, PolicySnapshot, StrictPolicyContract, VisionStalePolicy,
    VisionTargetLostPolicy,
};
#[cfg(test)]
use super::vision::{
    extract_top1_target, monotonic_ms_at, DetectorTargetIdentity, PolicyVisionSource,
    VisionFeatureCollector,
};
#[cfg(test)]
use super::{PolicyBackend, PolicyError};
#[cfg(test)]
use crate::model::{ArmConfig, JointLimit};
#[cfg(test)]
use crate::supervisor::{ArmSupervisor, SupervisorInner};
#[cfg(test)]
use std::path::PathBuf;
#[cfg(test)]
use std::sync::atomic::AtomicU64;
#[cfg(test)]
use std::sync::Arc;
#[cfg(test)]
use std::time::{Duration, Instant};

#[cfg(test)]
mod chunking_ring_tests;
#[cfg(test)]
mod chunking_gate_tests;
#[cfg(test)]
mod chunking_r1_r3_tests;
