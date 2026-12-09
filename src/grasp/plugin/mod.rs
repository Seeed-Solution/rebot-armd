//! Grasp strategies share the admission and macro-action runtime. Register new
//! implementations in StrategyRegistry::with_builtins.
mod ibvs_mask;
mod registry;

use crate::grasp::{BoxFuture, Orchestrator, PendingGrasp, PlannedGrasp};
use crate::macro_action::Stop;
use crate::model::ArmConfig;
use crate::supervisor::ArmError;

pub use registry::StrategyRegistry;

pub trait GraspStrategyPlugin: Send + Sync {
    /// Canonical snake_case name used in tasks, responses and capabilities.
    fn name(&self) -> &'static str;
    fn aliases(&self) -> &'static [&'static str] {
        &[]
    }
    fn availability(&self, config: &ArmConfig) -> Result<(), String>;
    /// Off-lock planning used for both live admission and dry-run.
    fn plan(&self, pending: PendingGrasp) -> Result<PlannedGrasp, ArmError>;
    fn execute<'a>(
        &'a self,
        orch: &'a Orchestrator,
        planned: &'a PlannedGrasp,
    ) -> BoxFuture<'a, Result<(bool, Option<f32>), Stop>>;
}
