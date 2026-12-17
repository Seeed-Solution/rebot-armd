//! Immutable, validated registry of compiled-in grasp strategy plugins.

use std::collections::HashSet;
use std::sync::{Arc, OnceLock};

#[cfg(feature = "ibvs-mask")]
use super::ibvs_mask::IbvsMaskPlugin;
use super::GraspStrategyPlugin;
use crate::grasp::Planner;

/// Registry of [`GraspStrategyPlugin`] implementations keyed by canonical name or alias.
#[derive(Default)]
pub struct StrategyRegistry {
    plugins: Vec<Arc<dyn GraspStrategyPlugin>>,
}

#[cfg_attr(not(feature = "ibvs-mask"), allow(dead_code))]
fn is_snake_case(s: &str) -> bool {
    let mut bytes = s.bytes();
    bytes.next().is_some_and(|b| b.is_ascii_lowercase())
        && bytes.all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

impl StrategyRegistry {
    pub fn new() -> Self {
        Self::default()
    }

    /// Register a plugin after validating snake_case naming, uniqueness, and `Planner` representability.
    #[cfg_attr(not(feature = "ibvs-mask"), allow(dead_code))]
    pub fn register(&mut self, plugin: Arc<dyn GraspStrategyPlugin>) {
        // Ensure canonical name -> representable plugin Planner -> resolve_plugin_in(registry) round-trips
        // before mutating self.plugins; rejects unsupported names such as uncompiled/unknown plugins.
        assert!(
            Planner::from_canonical_plugin(plugin.name()).is_some(),
            "grasp plugin {:?} has no representable Planner variant",
            plugin.name()
        );
        let mut seen = HashSet::from(["top_down", "legacy", "adaptive"]);
        #[cfg(not(feature = "ibvs-mask"))]
        seen.extend(["ibvs", "ibvs_mask"]);
        for name in std::iter::once(plugin.name()).chain(plugin.aliases().iter().copied()) {
            assert!(
                is_snake_case(name) && seen.insert(name) && self.get(name).is_none(),
                "invalid or duplicate grasp plugin name or alias {name:?}"
            );
        }
        self.plugins.push(plugin);
    }

    pub fn with_builtins() -> Self {
        #[cfg_attr(not(feature = "ibvs-mask"), allow(unused_mut))]
        let mut registry = Self::new();
        #[cfg(feature = "ibvs-mask")]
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
