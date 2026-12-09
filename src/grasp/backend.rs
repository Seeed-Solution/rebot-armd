//! Grasp planner backend selection, resolution, and device availability.
//!
//! All backends produce a [`super::PlannedGrasp`] for the shared macro-action runtime.

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::grasp_select::{BestRefusal, Strategy};
use crate::model::{ArmConfig, GraspBackendCapability};
use crate::motion::MotionError;
use crate::supervisor::ArmError;

use super::plugin::StrategyRegistry;
use super::{GraspRequest, TASK_UNSUPPORTED};

/// Grasp planner backend (`GraspTask.planner`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Planner {
    #[default]
    TopDown,
    Adaptive,
    Plugin(&'static str),
}

impl Serialize for Planner {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(self.name())
    }
}

impl<'de> Deserialize<'de> for Planner {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let name = String::deserialize(deserializer)?;
        Self::from_name(&name).ok_or_else(|| serde::de::Error::custom(format!("unknown grasp planner {name:?}")))
    }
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
    /// Core planners, listed before registered plugins.
    pub const ALL: [Planner; 2] = [Planner::TopDown, Planner::Adaptive];

    pub fn name(self) -> &'static str {
        match self {
            Self::TopDown => "top_down",
            Self::Adaptive => "adaptive",
            Self::Plugin(name) => name,
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "top_down" => Some(Self::TopDown),
            "adaptive" => Some(Self::Adaptive),
            _ => StrategyRegistry::global().resolve_name(name).map(Self::Plugin),
        }
    }

    pub fn from_strategy(strategy: Strategy) -> Self {
        match strategy {
            Strategy::Legacy => Self::TopDown,
            Strategy::Adaptive => Self::Adaptive,
        }
    }

    /// Resolve the planner once from the request body's compatibility alias `strategy`
    /// and the optional task's explicit `planner`.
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
        let req_strategy = parse_explicit_strategy(body)?;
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
        let grasp = grasp_supported(config);
        match self {
            Self::Plugin(name) => StrategyRegistry::global().get(name)
                .ok_or_else(|| format!("grasp plugin {name:?} is not registered"))?
                .availability(config),
            Self::TopDown => {
                if grasp {
                    Ok(())
                } else {
                    Err("needs a profile with kinematics, a gripper policy and a grasp setup".into())
                }
            }
            Self::Adaptive => {
                if grasp && config.arm_dof() == 6 {
                    Ok(())
                } else if !grasp {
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
pub fn parse_explicit_strategy(body: &Value) -> Result<Option<Planner>, MotionError> {
    match body.get("strategy") {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if s == "legacy" => Ok(Some(Planner::TopDown)),
        Some(Value::String(s)) if s == "adaptive" => Ok(Some(Planner::Adaptive)),
        Some(Value::String(s)) => StrategyRegistry::global().resolve_name(s)
            .map(|name| Some(Planner::Plugin(name)))
            .ok_or_else(|| MotionError::InvalidCommand(format!("unknown grasp strategy {s:?}"))),
        Some(_) => Err(MotionError::InvalidCommand("strategy must be a string or null".into())),
    }
}

/// True when the raw request body explicitly sets `strategy: "adaptive"`.
/// Used only to preserve `[request]` error wrapping for failures before `parse_grasp` runs.
pub(super) fn body_requests_adaptive(body: &Value) -> bool {
    body.get("strategy").and_then(Value::as_str) == Some("adaptive")
}

/// Compiled-in grasp backend capabilities for `config` (`capabilities.grasp_backends`).
pub fn backend_capabilities(config: &ArmConfig) -> Vec<GraspBackendCapability> {
    Planner::ALL
        .into_iter()
        .chain(StrategyRegistry::global().list().iter().map(|p| Planner::Plugin(p.name())))
        .map(|p| match p.availability(config) {
            Ok(()) => GraspBackendCapability {
                name: p.name().to_string(),
                available: true,
                reason: None,
            },
            Err(why) => GraspBackendCapability {
                name: p.name().to_string(),
                available: false,
                reason: Some(why),
            },
        })
        .collect()
}

/// Verify that `request.planner` is supported on `config`, mapping a task-sourced unavailability
/// to `TASK_UNSUPPORTED` (with task, planner, and remedy) and a `strategy`-sourced one to the
/// existing `UNSUPPORTED` error.
pub fn check_availability(request: &GraspRequest, config: &ArmConfig) -> Result<(), ArmError> {
    let Err(why) = request.planner.availability(config) else {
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
        Planner::Plugin(name) => format!("strategy {name:?} {why}"),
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
    fn plugin_names_round_trip_and_resolve_task_conflicts() {
        let plugin = Planner::Plugin("ibvs_mask");
        for name in ["ibvs", "ibvs_mask"] {
            assert_eq!(serde_json::from_value::<Planner>(json!(name)).unwrap(), plugin);
            let body = json!({"strategy": name});
            assert_eq!(Planner::resolve(&body, None, None).unwrap(), ResolvedPlanner { planner: plugin, source: PlannerSource::RequestStrategy });
            assert_eq!(Planner::resolve(&body, Some("pick"), Some(plugin)).unwrap(), ResolvedPlanner { planner: plugin, source: PlannerSource::Task });
        }
        assert_eq!(serde_json::to_value(plugin).unwrap(), json!("ibvs_mask"));
        let err = Planner::resolve(&json!({"strategy":"legacy"}), Some("pick"), Some(plugin)).unwrap_err();
        assert!(matches!(err, MotionError::InvalidCommand(ref m) if m.contains("legacy") && m.contains("ibvs_mask")));
        assert!(Planner::Plugin("missing").availability(&ArmConfig::rebot_dm()).unwrap_err().contains("not registered"));
    }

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
