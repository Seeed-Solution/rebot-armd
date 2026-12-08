use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::api::sandbox::validate_pack_id;
use crate::model::PolicyObservation;
use crate::motion::MotionError;
use crate::supervisor::ArmError;

use super::super::release_gate::VerifiedReleaseGate;
use super::super::PolicyError;

pub const DEFAULT_POLICY_FPS: f64 = 20.0;
pub const MIN_POLICY_FPS: f64 = 1.0;
pub const MIN_LIVE_POLICY_FPS: f64 = 10.0;
pub const MAX_POLICY_FPS: f64 = 50.0;
pub const MAX_POLICY_SECONDS: f64 = 86_400.0;
pub const DEFAULT_MAX_FIRST_STEP_RAD: f32 = 0.25;
/// Bounds of [`max_policy_input_age_ms`].
pub const MIN_POLICY_INPUT_AGE_MS: u64 = 50;
pub const MAX_POLICY_INPUT_AGE_MS: u64 = 200;
/// Warm-up inferences run before a policy run starts; the first one is discarded.
pub const WARMUP_INFERENCES: usize = 10;
/// Upper bound of the whole warm-up. Inference cannot be interrupted, so the warm-up stops
/// after the inference that crosses this bound and reports the samples taken so far.
pub const WARMUP_MAX_TOTAL: Duration = Duration::from_secs(5);
/// A live run is refused when the warm-up p50 exceeds this fraction of the period.
pub const SPEED_GATE_PERIOD_FRACTION: f64 = 0.5;
/// Length of the per-step inference-time ring behind `policy_stats.infer_us`.
pub const POLICY_STATS_RING: usize = 256;

/// Largest age of the joint positions a live target was computed from, measured from the
/// driver's feedback capture to the commit under the supervisor lock: two policy periods
/// (one for inference, one of slack), clamped to 50..=200 ms. 200 ms equals the servo
/// motion-frame timeout; 50 ms leaves room for feedback age and scheduling at 50 fps.
/// A target older than this is refused and the run ends with `STALE_INPUT`.
pub fn max_policy_input_age_ms(fps: f64) -> u64 {
    if !fps.is_finite() || fps <= 0.0 {
        return MAX_POLICY_INPUT_AGE_MS;
    }
    ((2000.0 / fps).round() as u64).clamp(MIN_POLICY_INPUT_AGE_MS, MAX_POLICY_INPUT_AGE_MS)
}

/// Largest age (ms) of the source observation behind a cached action-chunk entry:
/// `max_policy_input_age_ms(fps) + replan_every * period_ms`.
pub fn max_cached_chunk_source_age_ms(fps: f64, replan_every: usize) -> u64 {
    let base = max_policy_input_age_ms(fps);
    if !fps.is_finite() || fps <= 0.0 {
        return base;
    }
    let horizon_ms = ((replan_every as f64) * (1000.0 / fps)).round().max(0.0) as u64;
    base.saturating_add(horizon_ms)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolicyMode {
    Shadow,
    Live,
}

impl PolicyMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Shadow => "shadow",
            Self::Live => "live",
        }
    }
}

/// Copyable RT release-gate binding carried by executor-owned [`PolicyRun`] instances so
/// `armd-control` enforces real-arm artifact, calibration, and velocity-scale invariants with
/// zero heap ownership and zero frees on termination.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RtGateBinding {
    pub policy_sha256: crate::model::HolderLabel,
    pub calibration_digest: crate::model::HolderLabel,
    pub max_speed_scale: f64,
    pub production_release: bool,
}

/// Active policy run tracked by `SupervisorInner`.
#[derive(Debug, Clone)]
pub struct PolicyRun {
    pub action_id: u64,
    pub epoch_id: u64,
    pub connection_id: String,
    pub lease_generation: u64,
    pub policy_id: String,
    pub artifact_digest: String,
    pub backend: String,
    pub mode: PolicyMode,
    pub steps: u64,
    pub last_input_age_ms: Option<u64>,
    pub last_vision_age_ms: Option<u64>,
    pub vision_frame_id: Option<u64>,
    pub last_shadow_target: Option<Vec<f32>>,
    pub last_live_target: Option<Vec<f32>>,
    pub max_first_step_rad: f32,
    pub max_step_rad: Option<f32>,
    pub i_am_at_the_arm: bool,
    pub verified_release_gate: Option<VerifiedReleaseGate>,
    /// Copyable RT binding used on `OWNER_EXECUTOR` when `verified_release_gate` is `None`.
    pub(crate) rt_gate_binding: Option<RtGateBinding>,
    /// Authorization generation accepted with the currently installed live `servo_target`.
    pub(crate) live_target_auth_gen: Option<u64>,
    /// True for executor-owned runs recycled unconditionally into `SupervisorInner::policy_run_spare`.
    pub(crate) rt_owned: bool,
    /// Client-chosen monotonic attempt token owning this run (for cancellation isolation & runner ownership).
    pub(crate) load_token: u64,
    /// Preallocated slot index in `PolicyCancelSlots` for `load_token`.
    pub(crate) cancel_slot: u8,
    /// Optional absolute `max_seconds` run deadline enforced directly on `armd-control`.
    pub(crate) deadline: Option<Instant>,
    pub stop_reason: Option<String>,
    /// [`max_policy_input_age_ms`] for the run's rate (set by the runner; until then the
    /// bound for [`MIN_LIVE_POLICY_FPS`]).
    pub max_input_age_ms: u64,
    /// Per-step timing behind `ActionStatus::policy_stats`.
    pub step_stats: PolicyStepStats,
    /// Output authorization of targets waiting in the latest-target mailbox (see
    /// [`PolicyAuthorization`]); a hold or a vision invalidation revokes it.
    pub authorization: PolicyAuthorization,
    /// Largest camera-sample age a target may have when the RT consumes it (None: no vision),
    /// and whether an older one holds the run (`on_stale: hold`) instead of ending it.
    pub max_vision_age_ms: Option<u64>,
    pub vision_stale_hold: bool,
    pub residual_enabled: bool,
}

/// Output authorization generation of one policy run, shared between the run's state in the
/// core, the runner and the vision hub. A target is stamped with [`Self::current`] when its
/// inputs are sampled ([`crate::rt_core::mailbox::TargetFrame::policy_generation`]); the RT
/// applies it only while the generation is unchanged. [`Self::revoke`] (a vision hold, a
/// vision invalidation, a model or clock-handshake change) refuses every target stamped
/// before it. Never 0 (0 marks a frame that is not a policy frame). Lock-free: the RT only
/// loads it.
#[derive(Debug, Clone)]
pub struct PolicyAuthorization(Arc<AtomicU64>);

impl Default for PolicyAuthorization {
    fn default() -> Self { Self(Arc::new(AtomicU64::new(1))) }
}

impl PolicyAuthorization {
    const GEN_MASK: u64 = 0xFFFF_FFFF;

    #[inline]
    fn action_tag(action_id: u64) -> u64 {
        let t = action_id & Self::GEN_MASK;
        if t == 0 { 1 } else { t }
    }

    #[inline]
    fn next_gen(cur: u64) -> u64 {
        let g = (cur & Self::GEN_MASK).wrapping_add(1) & Self::GEN_MASK;
        if g == 0 { 1 } else { g }
    }

    pub fn current(&self) -> u64 { self.0.load(Ordering::Acquire) }

    /// Binds this shared RT authorization to `action_id` and advances the generation (0 allocs).
    pub(crate) fn bind_action(&self, action_id: u64) -> u64 {
        let tag = Self::action_tag(action_id);
        let mut cur = self.0.load(Ordering::Acquire);
        loop {
            let next = (tag << 32) | Self::next_gen(cur);
            match self.0.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                Ok(_) => return next,
                Err(actual) => cur = actual,
            }
        }
    }

    /// Unbinds `action_id` and advances the generation (CAS-scoped so a replacement run is untouched).
    pub(crate) fn unbind_action(&self, action_id: u64) {
        let tag = Self::action_tag(action_id);
        let mut cur = self.0.load(Ordering::Acquire);
        while (cur >> 32) == tag {
            let next = Self::next_gen(cur);
            match self.0.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                Ok(_) => return,
                Err(actual) => cur = actual,
            }
        }
    }

    /// Revokes targets ONLY while `action_id` still owns this authorization (returns `false`
    /// without mutating a replacement run's generation if the owner already changed).
    pub(crate) fn revoke_for_action(&self, action_id: u64) -> bool {
        let tag = Self::action_tag(action_id);
        let mut cur = self.0.load(Ordering::Acquire);
        while (cur >> 32) == tag {
            let next = (tag << 32) | Self::next_gen(cur);
            match self.0.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                Ok(_) => return true,
                Err(actual) => cur = actual,
            }
        }
        false
    }

    /// Revokes every target stamped so far (preserving any active action tag); returns the new generation.
    pub fn revoke(&self) -> u64 {
        let mut cur = self.0.load(Ordering::Acquire);
        loop {
            let next = (cur & !Self::GEN_MASK) | Self::next_gen(cur);
            match self.0.compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire) {
                Ok(_) => return next,
                Err(actual) => cur = actual,
            }
        }
    }
}

impl PolicyRun {
    /// Preallocated empty `PolicyRun` recycled in place by `OWNER_EXECUTOR` (0 RT alloc/free).
    pub(crate) fn preallocated_rt_spare(authorization: PolicyAuthorization) -> Self {
        Self {
            action_id: 0,
            epoch_id: 0,
            connection_id: String::with_capacity(crate::model::HolderLabel::CAPACITY),
            lease_generation: 0,
            policy_id: String::with_capacity(crate::model::HolderLabel::CAPACITY),
            artifact_digest: String::with_capacity(crate::model::HolderLabel::CAPACITY),
            backend: String::with_capacity(64),
            mode: PolicyMode::Shadow,
            steps: 0,
            last_input_age_ms: None,
            last_vision_age_ms: None,
            vision_frame_id: None,
            last_shadow_target: None,
            last_live_target: None,
            max_first_step_rad: DEFAULT_MAX_FIRST_STEP_RAD,
            max_step_rad: None,
            i_am_at_the_arm: false,
            verified_release_gate: None,
            rt_gate_binding: None,
            live_target_auth_gen: None,
            rt_owned: true,
            load_token: 0,
            cancel_slot: 0,
            deadline: None,
            stop_reason: None,
            max_input_age_ms: max_policy_input_age_ms(MIN_LIVE_POLICY_FPS),
            step_stats: PolicyStepStats::default(),
            authorization,
            max_vision_age_ms: None,
            vision_stale_hold: false,
            residual_enabled: false,
        }
    }

    pub(crate) fn release_gate_max_speed_scale(&self) -> Option<f64> {
        self.verified_release_gate
            .as_ref()
            .map(VerifiedReleaseGate::max_speed_scale)
            .or_else(|| self.rt_gate_binding.as_ref().map(|g| g.max_speed_scale))
    }

    pub(crate) fn gate_calibration_digest(&self) -> Option<&str> {
        self.verified_release_gate
            .as_ref()
            .map(VerifiedReleaseGate::calibration_digest)
            .or_else(|| self.rt_gate_binding.as_ref().map(|g| g.calibration_digest.as_str()))
    }

    pub(crate) fn gate_policy_sha256(&self) -> Option<&str> {
        self.verified_release_gate
            .as_ref()
            .map(VerifiedReleaseGate::policy_sha256)
            .or_else(|| self.rt_gate_binding.as_ref().map(|g| g.policy_sha256.as_str()))
    }

    /// [`Self::to_observation`] into `out`, reusing `vec_spare` for `last_shadow_target`
    /// transitions so `None <-> Some(Vec<f32>)` never allocates or frees on `armd-control`.
    pub fn to_observation_into_with_vec_spare(
        &self,
        active: bool,
        out: &mut PolicyObservation,
        vec_spare: &mut Vec<f32>,
    ) {
        use crate::rt_core::scratch::{copy_into, set_str};
        out.active = active;
        out.action_id = self.action_id;
        set_str(&mut out.policy_id, &self.policy_id);
        set_str(&mut out.artifact_digest, &self.artifact_digest);
        set_str(&mut out.backend, &self.backend);
        set_str(&mut out.mode, self.mode.as_str());
        out.steps = self.steps;
        out.last_input_age_ms = self.last_input_age_ms;
        out.last_vision_age_ms = self.last_vision_age_ms;
        out.vision_frame_id = self.vision_frame_id;
        match self.last_shadow_target.as_deref() {
            Some(src) => match out.last_shadow_target.as_mut() {
                Some(dst) => copy_into(dst, src),
                None => {
                    let mut v = std::mem::take(vec_spare);
                    copy_into(&mut v, src);
                    out.last_shadow_target = Some(v);
                }
            },
            None => {
                if let Some(old) = out.last_shadow_target.take() {
                    if old.capacity() >= vec_spare.capacity() {
                        *vec_spare = old;
                    }
                }
            }
        }
        out.stop_reason = self.stop_reason.as_deref().map(crate::model::HolderLabel::new);
        out.residual_enabled = self.residual_enabled;
    }

    /// [`Self::to_observation`] into `out`, reusing its memory.
    pub fn to_observation_into(&self, active: bool, out: &mut PolicyObservation) {
        use crate::rt_core::scratch::{set_opt, set_str};
        out.active = active;
        out.action_id = self.action_id;
        set_str(&mut out.policy_id, &self.policy_id);
        set_str(&mut out.artifact_digest, &self.artifact_digest);
        set_str(&mut out.backend, &self.backend);
        set_str(&mut out.mode, self.mode.as_str());
        out.steps = self.steps;
        out.last_input_age_ms = self.last_input_age_ms;
        out.last_vision_age_ms = self.last_vision_age_ms;
        out.vision_frame_id = self.vision_frame_id;
        set_opt(&mut out.last_shadow_target, self.last_shadow_target.as_ref());
        out.stop_reason = self.stop_reason.as_deref().map(crate::model::HolderLabel::new);
        out.residual_enabled = self.residual_enabled;
    }

    pub fn to_observation(&self, active: bool) -> PolicyObservation {
        PolicyObservation {
            active,
            action_id: self.action_id,
            policy_id: self.policy_id.clone(),
            artifact_digest: self.artifact_digest.clone(),
            backend: self.backend.clone(),
            mode: self.mode.as_str().to_string(),
            steps: self.steps,
            last_input_age_ms: self.last_input_age_ms,
            last_vision_age_ms: self.last_vision_age_ms,
            vision_frame_id: self.vision_frame_id,
            last_shadow_target: self.last_shadow_target.clone(),
            stop_reason: self.stop_reason.as_deref().map(crate::model::HolderLabel::new),
            residual_enabled: self.residual_enabled,
        }
    }
}

/// Warm-up inference time, published in the start ACK as `warmup_infer_us`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct WarmupInferUs {
    pub p50: u64,
    pub max: u64,
    /// Samples behind `p50` / `max` (the first inference is discarded when more than one ran).
    pub n: u64,
}

/// Result of the start speed gate: the warm-up against the run's period.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpeedGateReport {
    pub warmup: WarmupInferUs,
    pub period_us: u64,
    /// Highest rate the model holds by the gate rule: floor(0.5 / p50).
    pub max_fps: u64,
    /// p50 above [`SPEED_GATE_PERIOD_FRACTION`] of the period.
    pub too_slow: bool,
}

impl SpeedGateReport {
    pub fn new(warmup: WarmupInferUs, fps: f64) -> Self {
        let period_us = period_us_for_fps(fps);
        let too_slow = warmup.p50 as f64 > SPEED_GATE_PERIOD_FRACTION * period_us as f64;
        let max_fps = (SPEED_GATE_PERIOD_FRACTION * 1e6 / warmup.p50.max(1) as f64).floor() as u64;
        Self { warmup, period_us, max_fps, too_slow }
    }

    /// A live run (any mode that commands the arm, `live_sim` included) is refused with
    /// `POLICY_TOO_SLOW` when the model is too slow; a shadow run starts.
    pub fn check(&self, mode: PolicyMode) -> Result<(), ArmError> {
        if mode != PolicyMode::Live || !self.too_slow {
            return Ok(());
        }
        Err(ArmError::Rejected {
            status: 422,
            code: "POLICY_TOO_SLOW".into(),
            message: format!(
                "Policy inference is too slow for this rate: warm-up p50 {} us, max {} us (n={}) exceeds 50% of the {} us period; this model holds at most {} fps on this device",
                self.warmup.p50, self.warmup.max, self.warmup.n, self.period_us, self.max_fps
            ),
        })
    }

    /// Fields added to the start ACK (and to a `POLICY_TOO_SLOW` reject).
    pub fn ack_fields(&self) -> [(&'static str, Value); 4] {
        [
            ("warmup_infer_us", serde_json::json!(self.warmup)),
            ("too_slow", Value::Bool(self.too_slow)),
            ("period_us", serde_json::json!(self.period_us)),
            ("max_fps", serde_json::json!(self.max_fps)),
        ]
    }
}

/// Period in microseconds for a positive finite rate (0 otherwise).
pub fn period_us_for_fps(fps: f64) -> u64 {
    if !fps.is_finite() || fps <= 0.0 {
        return 0;
    }
    (1e6 / fps).round() as u64
}

/// Per-step timing of a policy run: counters plus a fixed ring of the last
/// [`POLICY_STATS_RING`] inference times. No allocation per step.
#[derive(Debug, Clone)]
pub struct PolicyStepStats {
    ring: [u32; POLICY_STATS_RING],
    len: usize,
    head: usize,
    steps: u64,
    overruns: u64,
    skipped: u64,
    period_us: u64,
    residual_enabled: bool,
}

impl Default for PolicyStepStats {
    fn default() -> Self {
        Self {
            ring: [0; POLICY_STATS_RING],
            len: 0,
            head: 0,
            steps: 0,
            overruns: 0,
            skipped: 0,
            period_us: 0,
            residual_enabled: false,
        }
    }
}

impl PolicyStepStats {
    pub fn set_period_us(&mut self, period_us: u64) {
        self.period_us = period_us;
    }

    pub fn set_residual_enabled(&mut self, enabled: bool) {
        self.residual_enabled = enabled;
    }

    /// One inference done. `infer_us` is the inference alone; `step_us` runs from the period
    /// tick to the commit point (inference + commit). A step longer than the period is an
    /// overrun; the runner skips missed ticks, so floor(step_us / period_us) periods get no target.
    pub fn record(&mut self, infer_us: u64, step_us: u64) {
        self.steps += 1;
        self.ring[self.head] = infer_us.min(u32::MAX as u64) as u32;
        self.head = (self.head + 1) % POLICY_STATS_RING;
        self.len = (self.len + 1).min(POLICY_STATS_RING);
        if self.period_us > 0 && step_us > self.period_us {
            self.overruns += 1;
            self.skipped += step_us / self.period_us;
        }
    }

    /// Record one target skipped due to mailbox backpressure (`Submitted::Busy`).
    pub fn record_skipped(&mut self) {
        self.skipped = self.skipped.saturating_add(1);
    }

    pub fn report(&self) -> crate::motion::PolicyStats {
        let mut sorted = [0u32; POLICY_STATS_RING];
        let n = self.len;
        sorted[..n].copy_from_slice(&self.ring[..n]);
        sorted[..n].sort_unstable();
        let rank = |q: f64| -> u64 {
            if n == 0 {
                return 0;
            }
            let idx = ((q * n as f64).ceil() as usize).clamp(1, n) - 1;
            sorted[idx] as u64
        };
        crate::motion::PolicyStats {
            steps: self.steps,
            overruns: self.overruns,
            skipped: self.skipped,
            infer_us: crate::motion::PolicyInferUs {
                p50: rank(0.5),
                p99: rank(0.99),
                max: if n == 0 { 0 } else { sorted[n - 1] as u64 },
            },
            period_us: self.period_us,
            residual_enabled: self.residual_enabled,
        }
    }
}

/// Parameters for `SupervisorInner::begin_policy_run`.
#[derive(Debug, Clone)]
pub struct PolicyRunStart {
    pub epoch_id: u64,
    pub connection_id: String,
    pub lease_generation: u64,
    pub policy_id: String,
    pub artifact_digest: String,
    pub backend: String,
    pub mode: PolicyMode,
    pub sim_only: bool,
    pub max_first_step_rad: Option<f32>,
    pub max_step_rad: Option<f32>,
    pub tag: Option<String>,
    pub i_am_at_the_arm: bool,
    pub verified_release_gate: Option<VerifiedReleaseGate>,
}

/// Parsed WS `/api/v1/action/policy/start` request.
#[derive(Debug, Clone)]
pub struct PolicyStartRequest {
    pub policy_id: String,
    pub mode: PolicyMode,
    pub sim_only: bool,
    pub max_seconds: Option<f64>,
    pub fps: Option<f64>,
    pub tag: Option<String>,
    pub i_am_at_the_arm: bool,
    pub release_gate: Option<Value>,
}

/// Validate an effective policy rate for the requested execution mode.
pub fn validate_policy_fps(mode: PolicyMode, fps: f64) -> Result<f64, MotionError> {
    if !fps.is_finite() || fps <= 0.0 {
        return Err(MotionError::InvalidCommand(
            "fps must be a positive finite number".into(),
        ));
    }
    let min_fps = match mode {
        PolicyMode::Live => MIN_LIVE_POLICY_FPS,
        PolicyMode::Shadow => MIN_POLICY_FPS,
    };
    if fps < min_fps || fps > MAX_POLICY_FPS {
        return Err(MotionError::InvalidCommand(format!(
            "fps for {} mode must be between {min_fps} and {MAX_POLICY_FPS}, got {fps}",
            mode.as_str()
        )));
    }
    Ok(fps)
}

/// Validate `max_seconds` and convert it into a monotonic `Instant` deadline without panicking.
pub fn compute_policy_deadline(max_seconds: Option<f64>) -> Result<Option<Instant>, MotionError> {
    let Some(secs) = max_seconds else {
        return Ok(None);
    };
    if !secs.is_finite() || secs <= 0.0 || secs > MAX_POLICY_SECONDS {
        return Err(MotionError::InvalidCommand(format!(
            "max_seconds must be a positive finite number <= {MAX_POLICY_SECONDS}"
        )));
    }
    let dur = Duration::try_from_secs_f64(secs).map_err(|_| {
        MotionError::InvalidCommand("max_seconds is out of representable duration range".into())
    })?;
    let deadline = Instant::now().checked_add(dur).ok_or_else(|| {
        MotionError::InvalidCommand("max_seconds overflows system clock instant".into())
    })?;
    Ok(Some(deadline))
}

pub fn parse_policy_start_request(body: &Value) -> Result<PolicyStartRequest, MotionError> {
    let policy_id = body
        .get("policy_id")
        .and_then(Value::as_str)
        .ok_or_else(|| MotionError::InvalidCommand("policy_id must be a non-empty string".into()))?;
    if !validate_pack_id(policy_id) {
        return Err(MotionError::InvalidCommand(format!(
            "policy_id '{policy_id}' is not a valid pack id"
        )));
    }

    let (mode, sim_only) = match body.get("mode").and_then(Value::as_str) {
        Some("shadow") => (PolicyMode::Shadow, false),
        Some("live_sim") => (PolicyMode::Live, true),
        Some("live") | Some("live_gated") => (PolicyMode::Live, false),
        Some(other) => {
            return Err(MotionError::InvalidCommand(format!(
                "unsupported policy mode '{other}'; expected 'shadow' or 'live'"
            )));
        }
        None => {
            return Err(MotionError::InvalidCommand(
                "mode must be 'shadow' or 'live'".into(),
            ));
        }
    };

    let max_seconds = match body.get("max_seconds") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let secs = v.as_f64().ok_or_else(|| {
                MotionError::InvalidCommand("max_seconds must be a positive finite number".into())
            })?;
            if !secs.is_finite() || secs <= 0.0 || secs > MAX_POLICY_SECONDS {
                return Err(MotionError::InvalidCommand(format!(
                    "max_seconds must be a positive finite number <= {MAX_POLICY_SECONDS}"
                )));
            }
            Some(secs)
        }
    };

    let fps = match body.get("fps") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let f = v.as_f64().ok_or_else(|| {
                MotionError::InvalidCommand("fps must be a positive finite number".into())
            })?;
            Some(validate_policy_fps(mode, f)?)
        }
    };

    let tag = match body.get("tag") {
        None | Some(Value::Null) => None,
        Some(v) => {
            let s = v.as_str().ok_or_else(|| {
                MotionError::InvalidCommand("tag must be a string".into())
            })?;
            Some(s.to_string())
        }
    };

    let i_am_at_the_arm = match body.get("i_am_at_the_arm") {
        None | Some(Value::Null) => false,
        Some(v) => v.as_bool().ok_or_else(|| {
            MotionError::InvalidCommand("i_am_at_the_arm must be a boolean".into())
        })?,
    };

    let release_gate = match body.get("release_gate") {
        None | Some(Value::Null) => None,
        Some(v) if v.is_object() => Some(v.clone()),
        Some(_) => {
            return Err(MotionError::InvalidCommand(
                "release_gate must be a JSON object".into(),
            ));
        }
    };

    Ok(PolicyStartRequest {
        policy_id: policy_id.to_string(),
        mode,
        sim_only,
        max_seconds,
        fps,
        tag,
        i_am_at_the_arm,
        release_gate,
    })
}

impl From<PolicyError> for ArmError {
    fn from(err: PolicyError) -> Self {
        let (status, code) = match &err {
            PolicyError::Io(_) => (404, "POLICY_IO_ERROR"),
            PolicyError::UnsupportedBackend(_) => (422, "UNSUPPORTED_BACKEND"),
            PolicyError::BackendLoad(_) | PolicyError::InferenceFailed(_) => {
                (422, "POLICY_LOAD_FAILED")
            }
            PolicyError::ReleaseGate(_) => (403, "RELEASE_GATE_INVALID"),
            PolicyError::ResourceBudget(_) => (413, "POLICY_TOO_LARGE"),
            PolicyError::InvalidPath(_)
            | PolicyError::InvalidManifest(_)
            | PolicyError::ExternalOnnxData(_)
            | PolicyError::InvalidUnits(_)
            | PolicyError::DimensionMismatch { .. }
            | PolicyError::NonFinite(_)
            | PolicyError::InvalidArtifact(_) => (422, "INVALID_POLICY"),
        };
        ArmError::Rejected {
            status,
            code: code.to_string(),
            message: err.to_string(),
        }
    }
}

/// Map warmup inference errors to WS start rejections, surfacing runtime `NonFinite` as
/// `NON_FINITE` (while manifest/artifact non-finite errors remain `INVALID_POLICY`).
pub fn warmup_error_to_arm_error(err: PolicyError) -> ArmError {
    match err {
        PolicyError::NonFinite(msg) => ArmError::Rejected {
            status: 422,
            code: "NON_FINITE".into(),
            message: PolicyError::NonFinite(msg).to_string(),
        },
        other => ArmError::from(other),
    }
}
