//! Internal plugin abstraction sharing admission, torque guards, and macro-action runtime.

#[cfg(feature = "ibvs-mask")]
mod ibvs_mask;
mod registry;
#[cfg(test)]
mod tests;

use serde_json::Value;

use crate::grasp::orchestrator::GraspOutcome;
use crate::grasp::{BoxFuture, GraspRequest, Orchestrator, PendingGrasp, PlannedGrasp};
use crate::macro_action::Stop;
use crate::model::ArmConfig;
use crate::rt_core::requests::actions::ActionPrepEnv;
use crate::supervisor::ArmError;

pub use registry::StrategyRegistry;

/// Safety and admission policy that every plugin MUST declare explicitly (no `Default`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PluginPolicy {
    pub requires_simulation: bool,
    pub supports_point_norm: bool,
    pub supports_measurement_ref: bool,
    pub requires_tcp_in_envelope: bool,
    pub requires_lift_settled: bool,
}

/// Internal strategy plugin contract for non-core grasp planners.
pub trait GraspStrategyPlugin: Send + Sync {
    /// Canonical snake_case name (`[a-z][a-z0-9_]*`) used in tasks, responses, and capabilities.
    fn name(&self) -> &'static str;

    fn aliases(&self) -> &'static [&'static str] {
        &[]
    }

    fn policy(&self) -> PluginPolicy;

    fn availability(&self, config: &ArmConfig) -> Result<(), String>;

    fn prepare_check(
        &self,
        env: &ActionPrepEnv,
        body: &Value,
        request: &GraspRequest,
    ) -> Result<(), ArmError>;

    fn plan(&self, pending: PendingGrasp) -> Result<PlannedGrasp, ArmError>;

    fn execute<'a>(
        &'a self,
        orch: &'a Orchestrator,
        planned: &'a PlannedGrasp,
    ) -> BoxFuture<'a, Result<GraspOutcome, Stop>>;
}
