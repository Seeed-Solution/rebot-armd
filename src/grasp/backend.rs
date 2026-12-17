//! Grasp planner backend selection, resolution, and device availability.
//! Planners share admission, macro-action execution and terminal publication.

use std::sync::Arc;

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::grasp_select::{BestRefusal, Strategy};
use crate::model::{ArmConfig, GraspBackendCapability};
use crate::motion::MotionError;
use crate::supervisor::ArmError;

use super::plugin::{GraspStrategyPlugin, StrategyRegistry};
use super::{GraspRequest, TASK_UNSUPPORTED};

/// Grasp planner backend (`GraspTask.planner`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Planner {
    #[default]
    TopDown,
    Adaptive,
    #[cfg(feature = "ibvs-mask")]
    #[serde(alias = "ibvs")]
    IbvsMask,
}

/// Where the effective [`Planner`] of a grasp request came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlannerSource {
    /// Neither request `strategy` nor task `planner` was set; fell back to `top_down`.
    Default,
    /// Selected by the request's compatibility alias `strategy`.
    RequestStrategy,
    /// Selected by the stored grasp task's `planner` field.
    Task,
}

/// Resolved planner and its provenance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResolvedPlanner {
    pub planner: Planner,
    pub source: PlannerSource,
}

impl Planner {
    /// All compiled-in planners, in capability-listing order.
    #[cfg(feature = "ibvs-mask")]
    pub const ALL: [Planner; 3] = [Planner::TopDown, Planner::Adaptive, Planner::IbvsMask];
    #[cfg(not(feature = "ibvs-mask"))]
    pub const ALL: [Planner; 2] = [Planner::TopDown, Planner::Adaptive];

    pub fn name(self) -> &'static str {
        match self {
            Self::TopDown => "top_down",
            Self::Adaptive => "adaptive",
            #[cfg(feature = "ibvs-mask")]
            Self::IbvsMask => "ibvs_mask",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "top_down" => Some(Self::TopDown),
            "adaptive" => Some(Self::Adaptive),
            #[cfg(feature = "ibvs-mask")]
            "ibvs_mask" | "ibvs" => Some(Self::IbvsMask),
            _ => None,
        }
    }

    pub fn from_strategy(strategy: Strategy) -> Self {
        match strategy {
            Strategy::Legacy => Self::TopDown,
            Strategy::Adaptive => Self::Adaptive,
        }
    }

    pub(crate) fn from_canonical_plugin(name: &str) -> Option<Self> {
        match name {
            #[cfg(feature = "ibvs-mask")]
            "ibvs_mask" => Some(Self::IbvsMask),
            _ => None,
        }
    }

    pub(crate) fn resolve_plugin_in(
        self,
        #[cfg_attr(not(feature = "ibvs-mask"), allow(unused_variables))] registry: &StrategyRegistry,
    ) -> Result<Option<Arc<dyn GraspStrategyPlugin>>, ArmError> {
        match self {
            Self::TopDown | Self::Adaptive => Ok(None),
            #[cfg(feature = "ibvs-mask")]
            Self::IbvsMask => registry.get(self.name()).map(Some).ok_or_else(|| {
                MotionError::Unsupported(format!("grasp strategy {:?} is not registered", self.name()))
                    .into()
            }),
        }
    }

    /// Resolve the planner once from the request body's compatibility alias `strategy`
    /// (`"legacy"` | `"adaptive"`) and the optional task's explicit `planner`.
    ///
    /// Precedence:
    /// - request `strategy` only -> used
    /// - task `planner` only -> used
    /// - both explicit and equal -> used (provenance stays `Task`)
    /// - both explicit and different -> `INVALID_COMMAND` naming both
    /// - neither -> `top_down`
    pub fn resolve(
        body: &Value,
        task_name: Option<&str>,
        task_planner: Option<Planner>,
    ) -> Result<ResolvedPlanner, MotionError> {
        Self::resolve_in(body, task_name, task_planner, StrategyRegistry::global())
    }

    pub(crate) fn resolve_in(
        body: &Value,
        task_name: Option<&str>,
        task_planner: Option<Planner>,
        registry: &StrategyRegistry,
    ) -> Result<ResolvedPlanner, MotionError> {
        let req_strategy = parse_explicit_planner_in(body, registry)?;
        match (task_planner, req_strategy) {
            (Some(tp), Some(rp)) => {
                if tp != rp {
                    let s_name = body["strategy"].as_str().unwrap_or(rp.name());
                    let task_label = task_name.unwrap_or("<unnamed>");
                    return Err(MotionError::InvalidCommand(format!(
                        "conflicting grasp planner: task {task_label:?} sets planner {:?} \
                         but request sets strategy {s_name:?} ({:?}); omit strategy when using a task",
                        tp.name(),
                        rp.name()
                    )));
                }
                Ok(ResolvedPlanner { planner: tp, source: PlannerSource::Task })
            }
            (Some(tp), None) => Ok(ResolvedPlanner { planner: tp, source: PlannerSource::Task }),
            (None, Some(rs)) => Ok(ResolvedPlanner {
                planner: rs,
                source: PlannerSource::RequestStrategy,
            }),
            (None, None) => Ok(ResolvedPlanner {
                planner: Self::TopDown,
                source: PlannerSource::Default,
            }),
        }
    }

    /// Static profile availability of this planner (`Ok(())` or the human-readable reason it is
    /// unavailable on `config`).
    pub fn availability(self, config: &ArmConfig) -> Result<(), String> {
        self.availability_in(config, StrategyRegistry::global())
    }

    pub(crate) fn availability_in(
        self,
        config: &ArmConfig,
        #[cfg_attr(not(feature = "ibvs-mask"), allow(unused_variables))] registry: &StrategyRegistry,
    ) -> Result<(), String> {
        let is_suction = config.active_tool.kind == "suction";
        let jaw_grasp = grasp_supported(config);
        let suction_grasp = is_suction
            && config.has_cartesian_with_gripper()
            && config.kinematics.is_some()
            && config.grasp.is_some();
        match self {
            #[cfg(feature = "ibvs-mask")]
            Self::IbvsMask => match registry.get(self.name()) {
                Some(plugin) => plugin.availability(config),
                None => Err(format!("grasp strategy {:?} is not registered", self.name())),
            },
            Self::TopDown => {
                if jaw_grasp || suction_grasp {
                    Ok(())
                } else {
                    Err("needs a profile with kinematics, a gripper policy (or suction tool) and a grasp setup".into())
                }
            }
            Self::Adaptive => {
                if is_suction {
                    Err("is not supported for suction tools; use top_down planner".into())
                } else if jaw_grasp && config.arm_dof() == 6 {
                    Ok(())
                } else if !jaw_grasp {
                    Err("needs a 6-DOF arm with kinematics, a gripper policy and a grasp setup".into())
                } else {
                    Err("needs a 6-DOF arm (the grasp orientation is fully constrained)".into())
                }
            }
        }
    }
}

fn grasp_supported(config: &ArmConfig) -> bool {
    config.has_cartesian_with_gripper()
        && config.kinematics.is_some()
        && config.gripper_policy.is_some()
        && config.grasp.is_some()
}

/// Parse an explicit `strategy` field on a grasp request (`None` when absent or `null`).
pub fn parse_explicit_strategy(body: &Value) -> Result<Option<Strategy>, MotionError> {
    match body.get("strategy") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if s == "legacy" => Ok(Some(Strategy::Legacy)),
        Some(Value::String(s)) if s == "adaptive" => Ok(Some(Strategy::Adaptive)),
        Some(_) => Err(MotionError::InvalidCommand(
            "strategy must be \"legacy\", \"adaptive\" or null".into(),
        )),
    }
}

pub(super) fn parse_explicit_planner(body: &Value) -> Result<Option<Planner>, MotionError> {
    parse_explicit_planner_in(body, StrategyRegistry::global())
}

pub(crate) fn parse_explicit_planner_in(
    body: &Value,
    registry: &StrategyRegistry,
) -> Result<Option<Planner>, MotionError> {
    if let Some(s) = body.get("strategy").and_then(Value::as_str) {
        if let Some(canonical) = registry.resolve_name(s) {
            if let Some(planner) = Planner::from_canonical_plugin(canonical) {
                return Ok(Some(planner));
            }
        }
    }
    parse_explicit_strategy(body).map(|strategy| strategy.map(Planner::from_strategy))
}

/// True when the raw request body explicitly sets `strategy: "adaptive"`.
/// Used only to preserve `[request]` error wrapping for failures before `parse_grasp` runs.
pub(super) fn body_requests_adaptive(body: &Value) -> bool {
    body.get("strategy").and_then(Value::as_str) == Some("adaptive")
}

/// Compiled-in grasp backend capabilities for `config` (`capabilities.grasp_backends`).
pub fn backend_capabilities(config: &ArmConfig) -> Vec<GraspBackendCapability> {
    backend_capabilities_filtered(config, true)
}

pub(crate) fn backend_capabilities_filtered(
    config: &ArmConfig,
    include_sim: bool,
) -> Vec<GraspBackendCapability> {
    backend_capabilities_in(config, include_sim, StrategyRegistry::global())
}

pub(crate) fn backend_capabilities_in(
    config: &ArmConfig,
    include_sim: bool,
    registry: &StrategyRegistry,
) -> Vec<GraspBackendCapability> {
    let mut caps: Vec<GraspBackendCapability> = [Planner::TopDown, Planner::Adaptive]
        .into_iter()
        .map(|p| capability_entry(p.name(), p.availability_in(config, registry)))
        .collect();
    for plugin in registry.list() {
        if include_sim || !plugin.policy().requires_simulation {
            caps.push(capability_entry(plugin.name(), plugin.availability(config)));
        }
    }
    caps
}

fn capability_entry(name: &str, availability: Result<(), String>) -> GraspBackendCapability {
    match availability {
        Ok(()) => GraspBackendCapability {
            name: name.to_string(),
            available: true,
            reason: None,
        },
        Err(why) => GraspBackendCapability {
            name: name.to_string(),
            available: false,
            reason: Some(why),
        },
    }
}

/// Verify that `request.planner` is supported on `config`, mapping a task-sourced unavailability
/// to `TASK_UNSUPPORTED` (with task, planner, and remedy) and a `strategy`-sourced one to the
/// existing `UNSUPPORTED` error.
pub fn check_availability(request: &GraspRequest, config: &ArmConfig) -> Result<(), ArmError> {
    check_availability_in(request, config, StrategyRegistry::global())
}

pub(crate) fn check_availability_in(
    request: &GraspRequest,
    config: &ArmConfig,
    registry: &StrategyRegistry,
) -> Result<(), ArmError> {
    let Err(why) = request.planner.availability_in(config, registry) else {
        return Ok(());
    };
    if request.planner_source == PlannerSource::Task {
        let task = request.task.as_deref().unwrap_or("?");
        let planner = request.planner.name();
        let message = format!(
            "task {task} needs planner {planner}: {why}; use a task with planner \"top_down\" or omit planner"
        );
        let refusal = BestRefusal {
            candidate_id: None,
            phase: "task".into(),
            code: TASK_UNSUPPORTED.into(),
            message: message.clone(),
            value: None,
            bound: None,
        };
        return Err(ArmError::Detailed {
            status: 422,
            code: TASK_UNSUPPORTED.into(),
            message: message.clone(),
            details: Box::new(serde_json::json!({
                "failing_phase": "task",
                "outcome": "infeasible",
                "planner": planner,
                "task_supported": false,
                "task_reason": message,
                "best_refusal": refusal.to_json(),
            })),
        });
    }
    let msg = match request.planner {
        #[cfg(feature = "ibvs-mask")]
        Planner::IbvsMask => format!("strategy ibvs_mask {why}"),
        Planner::Adaptive => format!("strategy \"adaptive\" {why}"),
        Planner::TopDown => format!("Grasp {why}"),
    };
    Err(MotionError::Unsupported(msg).into())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    #[test]
    fn resolve_precedence_and_conflicts() {
        let none = json!({});
        let leg = json!({"strategy": "legacy"});
        let adap = json!({"strategy": "adaptive"});

        assert_eq!(
            Planner::resolve(&none, None, None).unwrap(),
            ResolvedPlanner { planner: Planner::TopDown, source: PlannerSource::Default }
        );
        assert_eq!(
            Planner::resolve(&leg, None, None).unwrap(),
            ResolvedPlanner { planner: Planner::TopDown, source: PlannerSource::RequestStrategy }
        );
        assert_eq!(
            Planner::resolve(&adap, None, None).unwrap(),
            ResolvedPlanner { planner: Planner::Adaptive, source: PlannerSource::RequestStrategy }
        );
        assert_eq!(
            Planner::resolve(&none, Some("banana"), Some(Planner::Adaptive)).unwrap(),
            ResolvedPlanner { planner: Planner::Adaptive, source: PlannerSource::Task }
        );
        assert_eq!(
            Planner::resolve(&adap, Some("banana"), Some(Planner::Adaptive)).unwrap(),
            ResolvedPlanner { planner: Planner::Adaptive, source: PlannerSource::Task }
        );
        assert_eq!(
            Planner::resolve(&leg, Some("plain"), Some(Planner::TopDown)).unwrap(),
            ResolvedPlanner { planner: Planner::TopDown, source: PlannerSource::Task }
        );
        let err1 = Planner::resolve(&leg, Some("banana"), Some(Planner::Adaptive)).unwrap_err();
        let msg1 = err1.to_string();
        assert!(msg1.contains("adaptive") && msg1.contains("legacy") && msg1.contains("banana"), "{msg1}");
        let err2 = Planner::resolve(&adap, Some("plain"), Some(Planner::TopDown)).unwrap_err();
        let msg2 = err2.to_string();
        assert!(msg2.contains("top_down") && msg2.contains("adaptive") && msg2.contains("plain"), "{msg2}");
    }
}
