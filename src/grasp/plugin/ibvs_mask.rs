//! Thin `ibvs_mask` plugin adapter delegating to `orchestrator::ibvs_mask`.

use serde_json::Value;

use super::{GraspStrategyPlugin, PluginPolicy};
use crate::grasp::orchestrator::{ibvs_mask, GraspOutcome};
use crate::grasp::{BoxFuture, GraspRequest, Orchestrator, PendingGrasp, PlannedGrasp};
use crate::macro_action::Stop;
use crate::model::ArmConfig;
use crate::rt_core::requests::actions::ActionPrepEnv;
use crate::supervisor::ArmError;

pub(super) struct IbvsMaskPlugin;

impl GraspStrategyPlugin for IbvsMaskPlugin {
    fn name(&self) -> &'static str {
        "ibvs_mask"
    }

    fn aliases(&self) -> &'static [&'static str] {
        &["ibvs"]
    }

    fn policy(&self) -> PluginPolicy {
        PluginPolicy {
            requires_simulation: true,
            supports_point_norm: true,
            supports_measurement_ref: false,
            requires_tcp_in_envelope: true,
            requires_lift_settled: true,
        }
    }

    fn availability(&self, config: &ArmConfig) -> Result<(), String> {
        ibvs_mask::availability(config)
    }

    fn prepare_check(
        &self,
        env: &ActionPrepEnv,
        body: &Value,
        request: &GraspRequest,
    ) -> Result<(), ArmError> {
        ibvs_mask::check_camera(env, request)?;
        ibvs_mask::check_generation(body, request)?;
        Ok(())
    }

    fn plan(&self, pending: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
        ibvs_mask::plan(pending)
    }

    fn execute<'a>(
        &'a self,
        orch: &'a Orchestrator,
        planned: &'a PlannedGrasp,
    ) -> BoxFuture<'a, Result<GraspOutcome, Stop>> {
        Box::pin(ibvs_mask::execute(
            orch,
            planned,
            self.policy().requires_lift_settled,
        ))
    }
}
