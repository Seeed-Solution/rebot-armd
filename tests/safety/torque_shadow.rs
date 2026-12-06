//! Comprehensive integration, dual-owner parity, FakeBus fuzz, divergence-injection,
//! diagnostics/blackbox, clock normalization, ZeroOffsetDriver, kill-switch, and
//! shutdown/panic tests for `TorqueController` SHADOW mode (Reducer PR1).

include!("torque_shadow_part_1.rs");
include!("torque_shadow_part_2.rs");
include!("torque_shadow_part_3.rs");
include!("torque_shadow_pr2.rs");
include!("torque_shadow_pr2_fix.rs");
include!("torque_shadow_pr3.rs");
include!("torque_shadow_pr3_gaps.rs");
include!("torque_shadow_pr3_fix.rs");
include!("torque_shadow_pr4a_parity.rs");
include!("torque_shadow_pr4a_gaps.rs");
include!("torque_shadow_pr4a_r2.rs");
include!("torque_shadow_pr4a2_step2.rs");
