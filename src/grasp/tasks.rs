use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::supervisor::ArmError;

use super::{f, refusal_message, DetectionSource, GraspRequest, ModeInfo, PlannedGrasp, Planner, ResidentModels};

/// A named grasp task (`GraspSetup.tasks`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GraspTask {
    /// Grasp setup fields applied on top of the setup (before the request's `overrides`).
    #[serde(default)]
    pub overrides: serde_json::Map<String, Value>,
    /// What the vision provider must offer; checked before the grasp begins.
    #[serde(default, skip_serializing_if = "TaskRequires::is_empty")]
    pub requires: TaskRequires,
    /// Models the provider loads for the task (`POST /api/models` before the grasp begins).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub models: Option<TaskModels>,
    /// Grasp planner backend (defaults to `top_down`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub planner: Option<Planner>,
    /// Free text, at most 200 bytes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
}

impl GraspTask {
    /// Reject a task whose `models` explicitly unloads (`null`) a slot demanded by `requires`.
    pub(super) fn validate_static_requirements(&self, name: &str) -> Result<(), String> {
        validate_static_slot_conflict(name, &self.requires, self.models.as_ref())
    }
}

pub(super) fn validate_static_slot_conflict(
    name: &str,
    requires: &TaskRequires,
    models: Option<&TaskModels>,
) -> Result<(), String> {
    let Some(models) = models else { return Ok(()); };
    if let (Some(None), Some(kind)) = (&models.detector, requires.model_kind) {
        return Err(format!(
            "grasp task {name}: models.detector unloads the detector required by requires.model_kind {}",
            kind.name()
        ));
    }
    if let (Some(None), Some(depth)) = (&models.depth, requires.depth) {
        let want = match depth { DepthReq::Any => "any", DepthReq::Metric => "metric" };
        return Err(format!(
            "grasp task {name}: models.depth unloads the depth pipeline required by requires.depth {want}"
        ));
    }
    Ok(())
}

/// Refuse a loaded task whose `models` statically contradicts its `requires` at request
/// preparation (both dry-run and live, independent of provider availability).
pub(super) fn check_static_task_requirements(request: &GraspRequest) -> Result<(), ArmError> {
    let Some(name) = request.task.as_deref() else { return Ok(()); };
    let Err(why) = validate_static_slot_conflict(name, &request.requires, request.models.as_ref()) else {
        return Ok(());
    };
    let adaptive = request.planner == Planner::Adaptive;
    let mut details = serde_json::Map::new();
    details.insert("failing_phase".into(), serde_json::json!("task"));
    details.insert("outcome".into(), serde_json::json!("infeasible"));
    details.insert("task_supported".into(), serde_json::json!(false));
    details.insert("task_reason".into(), serde_json::json!(why));
    if adaptive {
        details.insert("adaptive_planner".into(), serde_json::json!(true));
    }
    if request.planner_source == super::PlannerSource::Task && request.planner != Planner::TopDown {
        details.insert("planner".into(), serde_json::json!(request.planner.name()));
    }
    let br = crate::grasp_select::BestRefusal {
        candidate_id: None,
        phase: "task".into(),
        code: TASK_UNSUPPORTED.into(),
        message: why.clone(),
        value: None,
        bound: None,
    };
    details.insert("best_refusal".into(), br.to_json());
    Err(ArmError::Detailed {
        status: 422,
        code: TASK_UNSUPPORTED.to_string(),
        message: if adaptive { format!("[task] {why}") } else { why },
        details: Box::new(Value::Object(details)),
    })
}

/// Perception requirements of a grasp task, compared with the provider's `GET /api/mode`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TaskRequires {
    /// `model.kind` of the loaded YOLO model (`detect` | `segment`); exact match.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub model_kind: Option<ModelKind>,
    /// Depth pipeline: `any` (`available.depth`) or `metric` (also `depth_model.metric`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub depth: Option<DepthReq>,
}

/// The provider's model slots a task sets (names of the provider catalogue, `GET /api/mode`
/// `models.catalogue`). Per slot: absent = keep, `null` = unload, a name = load.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TaskModels {
    #[serde(default, deserialize_with = "some_or_null", skip_serializing_if = "Option::is_none")]
    pub detector: Option<Option<String>>,
    #[serde(default, deserialize_with = "some_or_null", skip_serializing_if = "Option::is_none")]
    pub depth: Option<Option<String>>,
}

/// A present field: `null` -> `Some(None)` (an absent one stays `None` through `default`).
fn some_or_null<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Option<Option<String>>, D::Error> {
    Option::<String>::deserialize(d).map(Some)
}

impl TaskModels {
    fn slots(&self) -> [(&'static str, &Option<Option<String>>); 2] { [("detector", &self.detector), ("depth", &self.depth)] }

    pub(super) fn validate(&self) -> Result<(), String> {
        if self.detector.is_none() && self.depth.is_none() { return Err("models needs detector or depth".into()); }
        for (slot, v) in self.slots() {
            if let Some(Some(name)) = v {
                if name.is_empty() || name.len() > 64 { return Err(format!("models.{slot} must be null or a name of 1..64 bytes")); }
            }
        }
        Ok(())
    }

    /// The resident set after the switch (the provider's `resident`, with the slots this names).
    fn after(&self, resident: &ResidentModels) -> ResidentModels {
        ResidentModels {
            detector: self.detector.clone().unwrap_or_else(|| resident.detector.clone()),
            depth: self.depth.clone().unwrap_or_else(|| resident.depth.clone()),
        }
    }

    /// `POST /api/models` body when the provider's resident set differs (every slot this names;
    /// a provider without `models` in its mode always differs).
    pub fn switch_body(&self, mode: &ModeInfo) -> Option<Value> {
        if mode.models.as_ref().is_some_and(|m| self.after(&m.resident) == m.resident) { return None; }
        let mut body = serde_json::Map::new();
        for (slot, v) in self.slots() {
            if let Some(name) = v { body.insert(slot.into(), serde_json::json!(name)); }
        }
        Some(Value::Object(body))
    }
}

/// `requires.model_kind`, compared exactly with the provider's `model.kind` (rebot-vision:
/// `detect`, `segment` for an instance segmentation model, `obb` for an oriented box model).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelKind { Detect, Segment, Obb }

impl ModelKind {
    pub fn name(self) -> &'static str {
        match self { Self::Detect => "detect", Self::Segment => "segment", Self::Obb => "obb" }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DepthReq { Any, Metric }

impl TaskRequires {
    pub fn is_empty(&self) -> bool { self.model_kind.is_none() && self.depth.is_none() }

    /// `Err(reason)` when the provider (`mode`) cannot serve the requirements of task `task`.
    pub fn check(&self, task: &str, mode: &ModeInfo) -> Result<(), String> {
        if let Some(kind) = self.model_kind {
            if mode.reported && !mode.yolo_available {
                return Err(format!("task {task} needs model_kind {}, provider has no detector loaded", kind.name()));
            }
            match mode.model_kind.as_deref().filter(|_| mode.reported) {
                None => return Err(format!("task {task} needs model_kind {}, provider does not report model.kind", kind.name())),
                Some(have) if have != kind.name() => return Err(format!("task {task} needs model_kind {}, provider has {have}", kind.name())),
                Some(_) => {}
            }
        }
        if let Some(depth) = self.depth {
            let want = match depth { DepthReq::Any => "any", DepthReq::Metric => "metric" };
            if !mode.reported {
                return Err(format!("task {task} needs depth {want}, provider does not report depth"));
            }
            if !mode.depth_available {
                return Err(format!("task {task} needs depth {want}, provider has no depth pipeline"));
            }
            if depth == DepthReq::Metric && !mode.depth_metric {
                return Err(format!("task {task} needs depth metric, provider depth model is not metric"));
            }
        }
        Ok(())
    }
}

/// Task names: 1..=32 of `[a-z0-9_-]`.
pub(super) fn valid_task_name(name: &str) -> bool {
    (1..=32).contains(&name.len()) && name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_' || b == b'-')
}


/// Code of a grasp rejected because the provider cannot serve the task's requirements.
pub const TASK_UNSUPPORTED: &str = "TASK_UNSUPPORTED";

/// How long a preflight waits for the provider's swap (`/api/mode` polled).
const MODEL_SWITCH_TIMEOUT: Duration = Duration::from_secs(5);

/// Refusal code when a grasp carrying `measurement_ref` names a task that requires switching
/// vision models (which would bump `model_generation` and invalidate the ref).
pub const MEASUREMENT_REF_MODEL_SWITCH: &str = "MEASUREMENT_REF_MODEL_SWITCH";

/// Inputs to the shared ordered preflight ([`run_preflight`]).
#[derive(Debug, Clone)]
pub(super) struct PreflightSpec {
    pub task: Option<String>,
    pub requires: TaskRequires,
    pub models: Option<TaskModels>,
    pub planner: Planner,
    pub has_measurement_ref: bool,
}

impl PreflightSpec {
    pub(super) fn from_request(request: &GraspRequest) -> Self {
        Self {
            task: request.task.clone(),
            requires: request.requires,
            models: request.models.clone(),
            planner: request.planner,
            has_measurement_ref: request.measurement_ref.is_some(),
        }
    }
}

/// Execution mode for [`run_preflight`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum PreflightMode {
    /// Validate projected post-switch requirements, switch models if needed, then verify the
    /// live post-switch reading.
    Live,
    /// Evaluate the projected post-switch model set without switching or mutating the provider.
    DryRun,
}

/// Structured refusal returned identically by live and dry-run preflight.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) struct PreflightRefusal {
    pub status: u16,
    pub code: &'static str,
    pub phase: &'static str,
    pub message: String,
}

impl PreflightRefusal {
    fn into_arm_error(self, adaptive: bool) -> ArmError {
        if adaptive {
            let br = crate::grasp_select::BestRefusal {
                candidate_id: None,
                phase: self.phase.to_string(),
                code: self.code.to_string(),
                message: self.message.clone(),
                value: None,
                bound: None,
            };
            ArmError::Detailed {
                status: self.status,
                code: self.code.to_string(),
                message: format!("[{}] {}", self.phase, self.message),
                details: Box::new(serde_json::json!({
                    "failing_phase": self.phase,
                    "outcome": "infeasible",
                    "best_refusal": br.to_json(),
                })),
            }
        } else {
            ArmError::Rejected {
                status: self.status,
                code: self.code.to_string(),
                message: self.message,
            }
        }
    }
}

/// Result of [`run_preflight`], consumed by both live [`preflight`] and [`super::dry_run_task`].
#[derive(Debug, Clone)]
pub(super) struct PreflightOutcome {
    pub mode: Option<Result<ModeInfo, String>>,
    pub task: Option<(bool, Option<String>)>,
    pub needs_model_switch: bool,
    /// Set in dry-run when a task requires a switched model property not declared by the
    /// provider catalogue (e.g. `"depth_metric"`).
    pub requirement_unverified: Option<&'static str>,
    pub refusal: Option<PreflightRefusal>,
}

/// Check `requires` against the model set the provider WILL have after `models` is applied.
///
/// Unloaded slots (`models.<slot>: null`) count as absent; catalogued detector kinds and depth
/// `metric` flags are checked before any switch; unchanged or explicitly retained resident slots
/// are checked against the current `mode`. When `check_budget` is true (dry-run), the catalogue
/// ION budget is checked without issuing a swap.
///
/// Returns `Ok((switch_body, requirement_unverified))` when compatible, or
/// `Err((reason, needs_model_switch))` when refused.
fn evaluate_post_switch_requirements(
    task: &str,
    requires: &TaskRequires,
    models: Option<&TaskModels>,
    mode: &ModeInfo,
    check_budget: bool,
) -> Result<(Option<Value>, Option<&'static str>), (String, bool)> {
    let Some((want, body)) = models.and_then(|w| w.switch_body(mode).map(|b| (w, b))) else {
        return match requires.check(task, mode) {
            Ok(()) => Ok((None, None)),
            Err(why) => Err((why, false)),
        };
    };
    if check_budget {
        let budget = mode.models.as_ref().and_then(|pm| pm.budget(&want.after(&pm.resident)));
        if let Some(Err(why)) = budget {
            return Err((format!("task {task}: model switch refused: {why}"), true));
        }
    }
    // Validate declared catalogue slot kinds independently of `requires` (M1): assigning a depth
    // model to `detector` or a detector model to `depth` is rejected by the live provider as
    // `TASK_UNSUPPORTED`, so dry-run and live preflight both refuse it before issuing a swap.
    if let Some(Some(det_name)) = &want.detector {
        if let Some(have_kind) = mode.models.as_ref().and_then(|pm| pm.catalogue_kinds.get(det_name)) {
            if !matches!(have_kind.as_str(), "detect" | "segment" | "obb") {
                return Err((
                    format!("task {task}: model switch refused: model \"{det_name}\" has kind {have_kind}, not a detector"),
                    true,
                ));
            }
        }
    }
    if let Some(Some(depth_name)) = &want.depth {
        if let Some(have_kind) = mode.models.as_ref().and_then(|pm| pm.catalogue_kinds.get(depth_name)) {
            if have_kind != "depth" {
                return Err((
                    format!("task {task}: model switch refused: model \"{depth_name}\" has kind {have_kind}, not depth"),
                    true,
                ));
            }
        }
    }
    if let Some(req_kind) = requires.model_kind {
        match &want.detector {
            None => {
                let det_only = TaskRequires { model_kind: Some(req_kind), depth: None };
                if let Err(why) = det_only.check(task, mode) {
                    return Err((why, true));
                }
            }
            Some(None) => {
                return Err((
                    format!("task {task} needs model_kind {}, provider has no detector loaded", req_kind.name()),
                    true,
                ));
            }
            Some(Some(det_name)) => {
                if let Some(have_kind) = mode.models.as_ref().and_then(|pm| pm.catalogue_kinds.get(det_name)) {
                    if have_kind != req_kind.name() {
                        return Err((
                            format!("task {task} needs model_kind {}, provider has {have_kind}", req_kind.name()),
                            true,
                        ));
                    }
                } else if mode
                    .models
                    .as_ref()
                    .and_then(|pm| pm.resident.detector.as_deref())
                    == Some(det_name.as_str())
                {
                    let det_only = TaskRequires { model_kind: Some(req_kind), depth: None };
                    if let Err(why) = det_only.check(task, mode) {
                        return Err((why, true));
                    }
                }
            }
        }
    }
    let mut requirement_unverified: Option<&'static str> = None;
    if let Some(req_depth) = requires.depth {
        let want_depth = match req_depth { DepthReq::Any => "any", DepthReq::Metric => "metric" };
        match &want.depth {
            None => {
                let depth_only = TaskRequires { model_kind: None, depth: Some(req_depth) };
                if let Err(why) = depth_only.check(task, mode) {
                    return Err((why, true));
                }
            }
            Some(None) => {
                return Err((
                    format!("task {task} needs depth {want_depth}, provider has no depth pipeline"),
                    true,
                ));
            }
            Some(Some(depth_name)) => {
                if let Some(have_kind) = mode.models.as_ref().and_then(|pm| pm.catalogue_kinds.get(depth_name)) {
                    if have_kind != "depth" {
                        return Err((
                            format!("task {task} needs depth {want_depth}, provider has no depth pipeline"),
                            true,
                        ));
                    }
                }
                if req_depth == DepthReq::Metric {
                    match mode.models.as_ref().and_then(|pm| pm.catalogue_metric.get(depth_name).copied()) {
                        Some(true) => {}
                        Some(false) => {
                            return Err((
                                format!("task {task} needs depth metric, provider depth model is not metric"),
                                true,
                            ));
                        }
                        None => {
                            let retained_resident = mode
                                .models
                                .as_ref()
                                .and_then(|pm| pm.resident.depth.as_deref())
                                == Some(depth_name.as_str());
                            if retained_resident && mode.reported {
                                let depth_only = TaskRequires { model_kind: None, depth: Some(DepthReq::Metric) };
                                if let Err(why) = depth_only.check(task, mode) {
                                    return Err((why, true));
                                }
                            } else {
                                requirement_unverified = Some("depth_metric");
                            }
                        }
                    }
                }
            }
        }
    }
    Ok((Some(body), requirement_unverified))
}

/// Shared post-plan ordered preflight for both live grasps ([`preflight`]) and dry-run
/// ([`super::dry_run_task`]).
///
/// Dry-run contract: predicts refusals following from the stored task, setup, arm, target
/// geometry, and provider capability reported by `mode_info()` and `models.catalogue` at the time
/// of the call. Does not predict transient conditions (provider outages after the call, live
/// model-swap admission `VISION_BUSY`, or undeclared catalogue model properties). Task-free
/// `strategy` dry-runs do not probe the vision provider (1.6.3 behavior).
pub(super) async fn run_preflight(
    source: &dyn DetectionSource,
    spec: &PreflightSpec,
    selected_chord: bool,
    preflight_mode: PreflightMode,
) -> Result<PreflightOutcome, ArmError> {
    let require_online = selected_chord || spec.planner != Planner::TopDown;
    if let Some(task) = spec.task.as_deref().filter(|_| !spec.requires.is_empty() || spec.models.is_some()) {
        return preflight_task_reqs(source, task, spec, require_online, preflight_mode).await;
    }
    if selected_chord {
        return preflight_chord(source, spec, preflight_mode).await;
    }
    if preflight_mode == PreflightMode::Live {
        crate::vision_detector::reconcile_pending_swap(source).await?;
    }
    Ok(PreflightOutcome {
        mode: None,
        task: spec.task.as_ref().map(|_| (true, None)),
        needs_model_switch: false,
        requirement_unverified: None,
        refusal: None,
    })
}

async fn preflight_task_reqs(
    source: &dyn DetectionSource,
    task: &str,
    spec: &PreflightSpec,
    require_online: bool,
    preflight_mode: PreflightMode,
) -> Result<PreflightOutcome, ArmError> {
    let _serial = if preflight_mode == PreflightMode::Live {
        if spec.models.is_some() {
            Some(crate::vision_detector::begin_grasp_model_switch(source).await?)
        } else {
            crate::vision_detector::reconcile_pending_swap(source).await?;
            None
        }
    } else {
        None
    };
    let m = match source.mode_info().await {
        Ok(m) => m,
        Err(e) if require_online || preflight_mode == PreflightMode::DryRun => {
            let msg = format!("vision provider unreachable: {e}");
            return Ok(PreflightOutcome {
                mode: Some(Err(e)),
                task: Some((false, Some(msg.clone()))),
                needs_model_switch: false,
                requirement_unverified: None,
                refusal: Some(PreflightRefusal {
                    status: 503,
                    code: "DETECTION_UNAVAILABLE",
                    phase: "vision_preflight",
                    message: msg,
                }),
            });
        }
        Err(e) => {
            // Intentional 1.6.3 compatibility (pinned by
            // `task_requirement_on_a_legacy_provider_and_provider_down` in
            // `tests/test_grasp/grasp_part_3.rs`): live top-down grasps still admit when
            // `mode_info()` fails so the orchestrator fails with `DETECTION_UNAVAILABLE` using the
            // cached `planned.mode`.
            return Ok(PreflightOutcome {
                mode: Some(Err(e)),
                task: Some((true, None)),
                needs_model_switch: false,
                requirement_unverified: None,
                refusal: None,
            });
        }
    };
    let check_budget = preflight_mode == PreflightMode::DryRun;
    let (switch_body, requirement_unverified) = match evaluate_post_switch_requirements(
        task,
        &spec.requires,
        spec.models.as_ref(),
        &m,
        check_budget,
    ) {
        Ok(ok) => ok,
        Err((why, needs_switch)) => {
            return Ok(PreflightOutcome {
                mode: Some(Ok(m)),
                task: Some((false, Some(why.clone()))),
                needs_model_switch: needs_switch,
                requirement_unverified: None,
                refusal: Some(PreflightRefusal {
                    status: 422,
                    code: TASK_UNSUPPORTED,
                    phase: "task",
                    message: why,
                }),
            });
        }
    };
    let Some(body) = switch_body else {
        return Ok(PreflightOutcome {
            mode: Some(Ok(m)),
            task: Some((true, None)),
            needs_model_switch: false,
            requirement_unverified: None,
            refusal: None,
        });
    };
    if spec.has_measurement_ref {
        let msg = format!(
            "task {task} requires a model switch, which would invalidate measurement_ref"
        );
        return Ok(PreflightOutcome {
            mode: Some(Ok(m)),
            task: Some((false, Some(msg.clone()))),
            needs_model_switch: true,
            requirement_unverified,
            refusal: Some(PreflightRefusal {
                status: 422,
                code: MEASUREMENT_REF_MODEL_SWITCH,
                phase: "evidence",
                message: msg,
            }),
        });
    }
    if preflight_mode == PreflightMode::DryRun {
        return Ok(PreflightOutcome {
            mode: Some(Ok(m)),
            task: Some((true, Some("needs model switch".into()))),
            needs_model_switch: true,
            requirement_unverified,
            refusal: None,
        });
    }
    let post_mode = match switch_models(source, &body, task).await {
        Ok(res) => res,
        Err(why) => {
            return Ok(PreflightOutcome {
                mode: Some(Ok(m)),
                task: Some((false, Some(why.clone()))),
                needs_model_switch: true,
                requirement_unverified: None,
                refusal: Some(PreflightRefusal {
                    status: 422,
                    code: TASK_UNSUPPORTED,
                    phase: "task",
                    message: why,
                }),
            });
        }
    };
    let refusal = match &post_mode {
        Ok(pm) => spec.requires.check(task, pm).err().map(|why| PreflightRefusal {
            status: 422,
            code: TASK_UNSUPPORTED,
            phase: "task",
            message: why,
        }),
        Err(e) if require_online => Some(PreflightRefusal {
            status: 503,
            code: "DETECTION_UNAVAILABLE",
            phase: "vision_preflight",
            message: format!("vision provider unreachable: {e}"),
        }),
        Err(_) => None,
    };
    let task_verdict = match &refusal {
        Some(r) => Some((false, Some(r.message.clone()))),
        None => Some((true, None)),
    };
    Ok(PreflightOutcome {
        mode: Some(post_mode),
        task: task_verdict,
        needs_model_switch: true,
        requirement_unverified: None,
        refusal,
    })
}

async fn preflight_chord(
    source: &dyn DetectionSource,
    spec: &PreflightSpec,
    preflight_mode: PreflightMode,
) -> Result<PreflightOutcome, ArmError> {
    // Task-free `strategy` dry-runs keep 1.6.3 behavior (no provider probe).
    if preflight_mode == PreflightMode::DryRun && spec.task.is_none() {
        return Ok(PreflightOutcome {
            mode: None,
            task: None,
            needs_model_switch: false,
            requirement_unverified: None,
            refusal: None,
        });
    }
    if preflight_mode == PreflightMode::Live {
        crate::vision_detector::reconcile_pending_swap(source).await?;
    }
    let mode = source.mode_info().await;
    if let Err(e) = mode {
        let msg = format!("vision provider unreachable: {e}");
        return Ok(PreflightOutcome {
            mode: Some(Err(e)),
            task: spec.task.as_ref().map(|_| (false, Some(msg.clone()))),
            needs_model_switch: false,
            requirement_unverified: None,
            refusal: Some(PreflightRefusal {
                status: 503,
                code: "DETECTION_UNAVAILABLE",
                phase: "vision_preflight",
                message: msg,
            }),
        });
    }
    Ok(PreflightOutcome {
        mode: Some(mode),
        task: spec.task.as_ref().map(|_| (true, None)),
        needs_model_switch: false,
        requirement_unverified: None,
        refusal: None,
    })
}

/// Task check of a planned grasp, outside the supervisor lock and before the action begins.
/// For any request carrying a `measurement_ref`, runs the unconditional fresh-target gate FIRST
/// (before any model switch, macro install, or actuator command), then delegates to
/// [`run_preflight`] (`PreflightMode::Live`) so live and dry-run execute the same ordered checks.
pub async fn preflight(source: &dyn DetectionSource, planned: &mut PlannedGrasp) -> Result<(), ArmError> {
    if let Some(gate) = planned.fresh_target_gate.as_ref() {
        super::multiview::verify_fresh_target(source, gate, &mut planned.mode).await?;
        planned.fresh_target_verified = true;
    }
    let selected_chord = planned.adaptive.is_some();
    let is_adaptive = selected_chord || planned.request.planner == Planner::Adaptive;
    let spec = PreflightSpec::from_request(&planned.request);
    let outcome = run_preflight(source, &spec, selected_chord, PreflightMode::Live).await?;
    if outcome.mode.is_some() {
        planned.mode = outcome.mode;
    }
    if let Some(refusal) = outcome.refusal {
        return Err(refusal.into_arm_error(is_adaptive));
    }
    if let Some(gate) = planned.fresh_target_gate.as_ref() {
        let post_gen = planned
            .mode
            .as_ref()
            .and_then(|r| r.as_ref().ok())
            .and_then(|m| m.models.as_ref())
            .map(|pm| pm.generation);
        if gate.rec.model_generation.is_some() && post_gen != gate.rec.model_generation {
            planned.fresh_target_verified = false;
            super::multiview::verify_fresh_target(source, gate, &mut planned.mode).await?;
            planned.fresh_target_verified = true;
        }
    }
    if let Some(pa) = planned.adaptive.as_mut() {
        pa.expected_generation = planned
            .mode
            .as_ref()
            .and_then(|r| r.as_ref().ok())
            .and_then(|m| m.models.as_ref())
            .map(|pm| pm.generation);
    }
    Ok(())
}

/// `POST /api/models`, then `/api/mode` polled until the provider published the returned
/// generation and its swap is idle (or failed). Outer `Err(why)` is a `TASK_UNSUPPORTED` refusal
/// reason; inner `Err(io)` is an unreachable provider or swap timeout.
async fn switch_models(source: &dyn DetectionSource, body: &Value, task: &str) -> Result<Result<ModeInfo, String>, String> {
    let refused = |why: String| format!("task {task}: {why}");
    let mut attempt = crate::vision_detector::SwapAttemptGuard::begin();
    let (status, reply) = match source.set_models(body).await {
        Ok(r) => r,
        Err(e) => return Ok(Err(format!("model switch failed: {e}"))),
    };
    let error = reply.get("error").and_then(Value::as_str).unwrap_or("refused");
    match status {
        200..=299 => {}
        404 => {
            attempt.clear_definitive_refusal();
            return Err(refused("provider cannot switch models".into()));
        }
        409 if error == "SWAP_BUSY" => return Err(refused("model switch busy".into())),
        400..=499 => {
            attempt.clear_definitive_refusal();
            return Err(refused(format!("model switch refused: {}", refusal_message(error, f(&reply, &["need_mb"]), f(&reply, &["limit_mb"])))));
        }
        _ => return Ok(Err(format!("model switch failed: detector returned {status}"))),
    }
    let Some(generation) = reply.get("generation").and_then(Value::as_u64) else {
        return Ok(Err("model switch reply has no generation".into()));
    };
    attempt.set_generation(generation);
    let deadline = Instant::now() + MODEL_SWITCH_TIMEOUT;
    loop {
        let m = match source.mode_info().await {
            Ok(m) => m,
            Err(e) => return Ok(Err(e)),
        };
        if let Some(pm) = m.models.as_ref().filter(|pm| pm.generation >= generation && matches!(pm.swap_state.as_str(), "idle" | "failed")) {
            attempt.confirm_settled();
            if pm.swap_state == "failed" {
                return Err(refused(format!("model switch failed: {}", pm.swap_error.as_deref().unwrap_or("unknown error"))));
            }
            return Ok(Ok(m));
        }
        if Instant::now() >= deadline {
            return Ok(Err(format!("model switch did not finish within {} s", MODEL_SWITCH_TIMEOUT.as_secs())));
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

#[cfg(test)]
fn task_verdict(task: &str, requires: &TaskRequires, models: Option<&TaskModels>, mode: &ModeInfo) -> (bool, Option<String>) {
    match evaluate_post_switch_requirements(task, requires, models, mode, true) {
        Ok((Some(_), _)) => (true, Some("needs model switch".into())),
        Ok((None, _)) => (true, None),
        Err((why, _)) => (false, Some(why)),
    }
}


// Private-seam unit test (`task_verdict`, `ProviderModels::budget`); move to tests/grasp/ once S6 adds `feature = "testing"`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::grasp::GraspSetup;

    fn tasks_setup(tasks: Value) -> Result<GraspSetup, String> { GraspSetup::default().patched(&serde_json::json!({"tasks": tasks})) }

    #[test]
    fn task_models_are_tri_state_per_slot() {
        let s = tasks_setup(serde_json::json!({
            "a": {"models": {"detector": "seg"}}, "b": {"models": {"depth": null}}, "c": {"models": {"detector": null, "depth": "zd"}}})).unwrap();
        let m = |t: &str| s.tasks[t].models.clone().unwrap();
        assert_eq!(m("a"), TaskModels { detector: Some(Some("seg".into())), depth: None });
        assert_eq!(m("b"), TaskModels { detector: None, depth: Some(None) });
        assert_eq!(m("c"), TaskModels { detector: Some(None), depth: Some(Some("zd".into())) });
        // round trip: absent stays absent, null stays null
        assert_eq!(serde_json::to_value(&s.tasks["b"]).unwrap(), serde_json::json!({"overrides": {}, "models": {"depth": null}}));
        for bad in [serde_json::json!({"models": {}}), serde_json::json!({"models": {"detector": ""}}),
                    serde_json::json!({"models": {"detector": "x".repeat(65)}}), serde_json::json!({"models": {"gpu": "x"}}),
                    serde_json::json!({"models": {"detector": 3}})] {
            assert!(tasks_setup(serde_json::json!({"a": bad.clone()})).is_err(), "{bad}");
        }
        // the switch body names every slot of the task when the resident set differs
        let mode = |det: Option<&str>, depth: Option<&str>| ModeInfo::parse(Some(&serde_json::json!({"mode": "yolo",
            "models": {"generation": 3, "swap": {"state": "idle", "generation": 3}, "resident": {"detector": det, "depth": depth},
                       "catalogue": [{"name": "seg", "kind": "segment", "ion_mb": 19.5}, {"name": "zd", "kind": "depth", "ion_mb": 20.5},
                                     {"name": "det", "kind": "detect"}]},
            "ion": {"base_mb": 21.5, "used_mb": 41.0, "total_mb": 62.9, "reserve_mb": 8.0}})));
        assert_eq!(m("a").switch_body(&mode(Some("seg"), Some("zd"))), None);
        assert_eq!(m("a").switch_body(&mode(Some("det"), None)), Some(serde_json::json!({"detector": "seg"})));
        assert_eq!(m("c").switch_body(&mode(Some("det"), None)), Some(serde_json::json!({"detector": null, "depth": "zd"})));
        assert_eq!(m("b").switch_body(&mode(Some("det"), None)), None);
        assert!(m("b").switch_body(&ModeInfo::parse(Some(&serde_json::json!({"mode": "yolo"})))).is_some(), "no models: always switch");
        // provider state and the catalogue budget
        let pm = mode(Some("det"), None).models.unwrap();
        assert_eq!((pm.generation, pm.swap_state.as_str(), pm.ion), (3, "idle", Some([21.5, 62.9, 8.0])));
        assert_eq!(pm.catalogue.get("det"), Some(&None));
        let set = |d: &str, z: Option<&str>| ResidentModels { detector: Some(d.into()), depth: z.map(str::to_string) };
        assert_eq!(pm.budget(&set("seg", None)), Some(Ok(())));
        assert_eq!(pm.budget(&set("seg", Some("zd"))), Some(Err("ION_BUDGET (need 69.5 MB, limit 62.9 MB)".into())));
        assert_eq!(pm.budget(&set("det", Some("zd"))), None, "det has no ion_mb");
        let req = TaskRequires { model_kind: Some(ModelKind::Segment), depth: None };
        assert_eq!(task_verdict("a", &req, Some(&m("a")), &mode(Some("det"), Some("zd"))),
                   (false, Some("task a: model switch refused: ION_BUDGET (need 69.5 MB, limit 62.9 MB)".into())));
        assert_eq!(task_verdict("a", &req, Some(&m("a")), &mode(Some("det"), None)), (true, Some("needs model switch".into())));
        assert!(!task_verdict("a", &req, Some(&m("a")), &mode(Some("seg"), None)).0, "model.kind not reported");
    }

    #[tokio::test]
    async fn run_preflight_refuses_unloaded_required_slots_and_kind_conflict_without_switching() {
        use std::sync::atomic::{AtomicUsize, Ordering};
        struct SpySource {
            mode: ModeInfo,
            switches: AtomicUsize,
        }
        impl DetectionSource for SpySource {
            fn inference_enabled(&self) -> crate::grasp::BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(false) }) }
            fn set_inference(&self, _: bool) -> crate::grasp::BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
            fn next_frame(&self, _: Option<u64>, _: u64) -> crate::grasp::BoxFuture<'_, Result<Option<crate::grasp::DetectionFrame>, String>> { Box::pin(async { Ok(None) }) }
            fn mode_info(&self) -> crate::grasp::BoxFuture<'_, Result<ModeInfo, String>> {
                let m = self.mode.clone();
                Box::pin(async move { Ok(m) })
            }
            fn set_models(&self, _: &Value) -> crate::grasp::BoxFuture<'_, Result<(u16, Value), String>> {
                self.switches.fetch_add(1, Ordering::SeqCst);
                Box::pin(async { Ok((202, serde_json::json!({"generation": 4}))) })
            }
        }
        let mode = ModeInfo::parse(Some(&serde_json::json!({
            "mode": "yolo",
            "available": {"yolo": true, "depth": true},
            "model": {"kind": "segment"},
            "depth_model": {"metric": true},
            "models": {
                "generation": 3,
                "swap": {"state": "idle", "generation": 3},
                "resident": {"detector": "seg", "depth": "zd"},
                "catalogue": [
                    {"name": "seg", "kind": "segment", "ion_mb": 19.5},
                    {"name": "det", "kind": "detect", "ion_mb": 8.5},
                    {"name": "zd", "kind": "depth", "ion_mb": 20.5}
                ]
            }
        })));
        let cases = [
            // Unloading depth while requiring metric depth
            PreflightSpec {
                task: Some("unload_depth".into()),
                requires: TaskRequires { model_kind: None, depth: Some(DepthReq::Metric) },
                models: Some(TaskModels { detector: None, depth: Some(None) }),
                planner: Planner::Adaptive,
                has_measurement_ref: false,
            },
            // Unloading detector while requiring segment kind
            PreflightSpec {
                task: Some("unload_det".into()),
                requires: TaskRequires { model_kind: Some(ModelKind::Segment), depth: None },
                models: Some(TaskModels { detector: Some(None), depth: None }),
                planner: Planner::Adaptive,
                has_measurement_ref: false,
            },
            // Switching detector to detect while requiring segment
            PreflightSpec {
                task: Some("wrong_kind".into()),
                requires: TaskRequires { model_kind: Some(ModelKind::Segment), depth: None },
                models: Some(TaskModels { detector: Some(Some("det".into())), depth: None }),
                planner: Planner::Adaptive,
                has_measurement_ref: false,
            },
        ];
        for spec in cases {
            let src = SpySource { mode: mode.clone(), switches: AtomicUsize::new(0) };
            let dry = run_preflight(&src, &spec, true, PreflightMode::DryRun).await.unwrap();
            let live = run_preflight(&src, &spec, true, PreflightMode::Live).await.unwrap();
            assert_eq!(dry.refusal.as_ref().map(|r| r.code), Some(TASK_UNSUPPORTED), "{spec:?}");
            assert_eq!(live.refusal.as_ref().map(|r| r.code), Some(TASK_UNSUPPORTED), "{spec:?}");
            assert_eq!(dry.refusal.as_ref().map(|r| &r.message), live.refusal.as_ref().map(|r| &r.message));
            assert_eq!(src.switches.load(Ordering::SeqCst), 0, "doomed task must not switch models: {spec:?}");
        }
    }
}
