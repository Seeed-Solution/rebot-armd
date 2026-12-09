use std::sync::{Arc, OnceLock};

use super::{ibvs_mask::IbvsMaskPlugin, GraspStrategyPlugin};

#[derive(Default)]
pub struct StrategyRegistry {
    plugins: Vec<Arc<dyn GraspStrategyPlugin>>,
}

impl StrategyRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn register(&mut self, plugin: Arc<dyn GraspStrategyPlugin>) {
        let mut names = std::collections::HashSet::from(["top_down", "legacy", "adaptive"]);
        for name in std::iter::once(plugin.name()).chain(plugin.aliases().iter().copied()) {
            assert!(
                !name.is_empty() && names.insert(name) && self.get(name).is_none(),
                "invalid or duplicate grasp plugin name or alias {name:?}"
            );
        }
        self.plugins.push(plugin);
    }

    pub fn with_builtins() -> Self {
        let mut registry = Self::new();
        registry.register(Arc::new(IbvsMaskPlugin));
        registry
    }

    pub fn get(&self, name_or_alias: &str) -> Option<Arc<dyn GraspStrategyPlugin>> {
        self.plugins
            .iter()
            .find(|p| p.name() == name_or_alias || p.aliases().contains(&name_or_alias))
            .cloned()
    }

    pub fn resolve_name(&self, name_or_alias: &str) -> Option<&'static str> {
        self.get(name_or_alias).map(|p| p.name())
    }

    pub fn list(&self) -> &[Arc<dyn GraspStrategyPlugin>] {
        &self.plugins
    }

    pub fn global() -> &'static Self {
        static REGISTRY: OnceLock<StrategyRegistry> = OnceLock::new();
        REGISTRY.get_or_init(Self::with_builtins)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grasp::{BoxFuture, Orchestrator, PendingGrasp, PlannedGrasp};
    use crate::{macro_action::Stop, ArmConfig, ArmError};

    struct Mock(&'static str, &'static [&'static str]);
    impl GraspStrategyPlugin for Mock {
        fn name(&self) -> &'static str {
            self.0
        }
        fn aliases(&self) -> &'static [&'static str] {
            self.1
        }
        fn availability(&self, _: &ArmConfig) -> Result<(), String> {
            Ok(())
        }
        fn plan(&self, _: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
            unreachable!()
        }
        fn execute<'a>(
            &'a self,
            _: &'a Orchestrator,
            _: &'a PlannedGrasp,
        ) -> BoxFuture<'a, Result<(bool, Option<f32>), Stop>> {
            unreachable!()
        }
    }

    #[test]
    fn discovery_uses_registration_and_aliases() {
        let mut registry = StrategyRegistry::new();
        let custom: Arc<dyn GraspStrategyPlugin> = Arc::new(Mock("test_grasp", &["mock"]));
        registry.register(custom.clone());
        assert!(Arc::ptr_eq(&registry.get("mock").unwrap(), &custom));
        assert_eq!(registry.resolve_name("test_grasp"), Some("test_grasp"));
        assert_eq!(registry.resolve_name("mock"), Some("test_grasp"));
        assert!(Arc::ptr_eq(&registry.list()[0], &custom));
        assert_eq!(
            StrategyRegistry::global().resolve_name("ibvs"),
            Some("ibvs_mask")
        );
    }

    #[test]
    fn rejects_alias_collisions_atomically() {
        for mock in [
            Mock("legacy", &[]),
            Mock("custom", &["adaptive"]),
            Mock("ibvs", &[]),
            Mock("custom", &["ibvs_mask"]),
            Mock("custom", &["custom"]),
        ] {
            let mut r = StrategyRegistry::with_builtins();
            assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(
                || r.register(Arc::new(mock))
            ))
            .is_err());
            assert_eq!(r.list().len(), 1);
        }
    }
}
