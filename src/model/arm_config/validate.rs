use super::*;

impl ArmConfig {
    /// Validate configuration invariants and auto-normalize joint names
    pub fn validate(&mut self) -> Result<(), String> {
        self.validate_inner(true)
    }

    /// Runtime re-validation after hardware driver limit narrowing: enforces every hard-limit,
    /// resting-pose, home-position, and gripper invariant while validating raw planning fields
    /// independently of narrowed hard bounds so a clipped/empty planning intersection never
    /// triggers a hardware joint-limit fault or blocks rearm.
    pub(crate) fn validate_runtime_narrowed(&mut self) -> Result<(), String> {
        self.validate_inner(false)
    }

    fn validate_inner(&mut self, check_planning_against_hard: bool) -> Result<(), String> {
        if self.profile_version == 0 || self.profile_version > ARM_PROFILE_VERSION {
            return Err(format!(
                "profile_version {} is not supported (this armd reads 1..={ARM_PROFILE_VERSION})",
                self.profile_version
            ));
        }
        if self.camera_mount.body_size_m.is_some_and(|b| !b.iter().all(|v| v.is_finite() && *v > 0.0 && *v <= 0.2)) {
            return Err("camera_mount.body_size_m must be three sizes in (0, 0.2] m".into());
        }
        if self.dof == 0 {
            return Err("DOF cannot be zero".into());
        }
        if self.dof > MAX_MOTION_DOF {
            return Err(format!(
                "DOF {} exceeds maximum supported {MAX_MOTION_DOF} (up to {} arm joints + gripper)",
                self.dof,
                crate::chain::MAX_CHAIN_JOINTS
            ));
        }
        if let Some(t) = &self.calibration_tool { t.validate()?; }
        if let Some(cell_path) = &self.cell {
            if cell_path.trim().is_empty() {
                return Err("cell path must not be empty".into());
            }
        }
        if let Some(cell_host) = &self.cell_host {
            if !crate::cell::is_valid_identifier(cell_host) {
                return Err(format!(
                    "cell_host must match [A-Za-z0-9][A-Za-z0-9_-]{{0,63}}, got {cell_host:?}"
                ));
            }
        }
        if self.limits.len() != self.dof {
            return Err(format!("Limits length {} does not match DOF {}", self.limits.len(), self.dof));
        }
        if let Some(home) = self.zero_reference_home()? {
            let conflict = self.home_positions.len() == self.dof
                && self.home_positions.iter().zip(&home).any(|(a, b)| (a - b).abs() > 1e-6);
            if conflict {
                return Err(format!("home_positions {:?} conflict with zero_reference (joint angles {home:?}); omit home_positions", self.home_positions));
            }
            self.home_positions = home;
        }
        if self.home_positions.len() != self.dof {
            return Err(format!("Home positions length {} does not match DOF {}", self.home_positions.len(), self.dof));
        }
        if self.joint_names.len() != self.dof {
            self.joint_names.resize_with(self.dof, || "joint".to_string());
        }
        if self.control_frequency_hz == 0 || self.control_frequency_hz > 1000
            || !self.max_temperature.is_finite() || self.max_temperature <= 5.0
            || !self.following_error.max_error_rad.is_finite() || self.following_error.max_error_rad <= 0.0
            || self.following_error.persistence_ms == 0
            || self.max_jerk.is_some_and(|j| !j.is_finite() || j <= 0.0) {
            return Err("Invalid control, temperature, following-error or jerk configuration".into());
        }
        let age_ms = self.resolved_tx_frame_max_age_ms();
        if !(45..=500).contains(&age_ms) {
            return Err(format!("tx_frame_max_age_ms ({age_ms} ms) must be in 45..=500 ms"));
        }
        {
            let period_ms = (1000 / u64::from(self.control_frequency_hz.max(1))).max(1);
            let half_period_ms = period_ms / 2;
            let max_ms = half_period_ms.min(age_ms);
            if max_ms == 0 {
                return Err(format!(
                    "control_frequency_hz ({}) has period {period_ms} ms; half control period is < 1 ms for tx_budget_ms",
                    self.control_frequency_hz
                ));
            }
            let ms = self.resolved_tx_budget_ms();
            if ms == 0 || ms > max_ms {
                return Err(format!(
                    "effective tx_budget_ms ({ms} ms) must be in 1..={max_ms} (tx_budget_ms <= period/2 = {half_period_ms} ms at {} Hz, frame max age {age_ms} ms)",
                    self.control_frequency_hz
                ));
            }
        }
        {
            let min_stall_ticks = self.min_tx_stall_ticks();
            if let Some(ticks) = self.tx_stall_ticks {
                if ticks < min_stall_ticks {
                    return Err(format!(
                        "tx_stall_ticks ({ticks}) must be >= {min_stall_ticks} (ceil({age_ms} ms / period) + 1 at {} Hz)",
                        self.control_frequency_hz
                    ));
                }
            }
        }
        if let Some(cap) = self.planned_max_velocity {
            if !cap.is_finite() || cap <= 0.0 {
                return Err("planned_max_velocity must be positive finite".into());
            }
            if cap / POSVEL_LAG_GAIN >= self.following_error.max_error_rad {
                return Err(format!(
                    "planned_max_velocity {cap} rad/s implies an expected lag {:.3} rad at or above the following-error bound {} rad",
                    cap / POSVEL_LAG_GAIN, self.following_error.max_error_rad));
            }
        }
        if let Some(cap) = &self.speed_cap { cap.validate()?; }
        if let Some(scale) = self.jog_speed_scale_max {
            if !scale.is_finite() || scale <= 0.0 || scale > 1.0 {
                return Err("jog_speed_scale_max must be finite in (0, 1]".into());
            }
        }
        if let Some(j) = &self.jog { j.validate()?; }
        crate::jog::lag::validate_config(self)?;
        if let Some(b) = &self.backlash_approach { b.validate(&self.joint_names, &self.arm_joint_indices())?; }
        if let Some(c) = &self.collision { c.validate()?; }
        if let Some(t) = &self.torque_guard {
            t.validate()?;
            if t.enabled && self.damiao_ranges.is_none() {
                return Err("torque_guard needs damiao_ranges (the per-joint torque mapping range TMAX)".into());
            }
        }
        if let Some(p) = &self.power_budget { p.validate(self.dof)?; }
        if let Some(expected) = &self.expected_timeout_counts {
            const MAX_EXPECTED_TIMEOUT_COUNTS: u32 = 20_000;
            if expected.len() != self.dof {
                return Err(format!(
                    "expected_timeout_counts needs {} entries (one per joint), got {}",
                    self.dof,
                    expected.len()
                ));
            }
            for (j, entry) in expected.iter().enumerate() {
                if let Some(c) = *entry {
                    if c > MAX_EXPECTED_TIMEOUT_COUNTS {
                        return Err(format!(
                            "expected_timeout_counts[{j}] ({c}) must be in 0..={MAX_EXPECTED_TIMEOUT_COUNTS}"
                        ));
                    }
                }
            }
        }
        if let Some(caps) = &self.servo_max_velocity {
            if caps.len() != self.dof || caps.iter().flatten().any(|v| !v.is_finite() || *v <= 0.0) {
                return Err(format!("servo_max_velocity needs {} entries, each null or positive finite", self.dof));
            }
        }
        if !self.servo_max_lead_rad.is_finite() || self.servo_max_lead_rad <= 0.0
            || self.servo_max_lead_rad >= self.following_error.max_error_rad {
            return Err(format!(
                "servo_max_lead_rad {} must be positive and below the following-error bound {} rad",
                self.servo_max_lead_rad, self.following_error.max_error_rad));
        }
        if !self.rest_pose_tolerance_rad.is_finite() || self.rest_pose_tolerance_rad <= 0.0 {
            return Err(format!("rest_pose_tolerance_rad {} must be finite and positive", self.rest_pose_tolerance_rad));
        }
        let builtin = self.kinematics == Some(KinematicsModel::RebotDevArm) || self.gravity_model == Some(GravityModel::RebotDevArm);
        if builtin && self.uses_urdf() {
            return Err("kinematics and gravity_model must both be RebotDevArm or both Urdf".into());
        }
        if self.uses_urdf() {
            if self.model_offsets_rad.is_some() {
                return Err("model_offsets_rad is for the built-in model; a URDF chain sets chain.joints[].offset_rad".into());
            }
        } else {
            // the built-in model needs no file; keep it in step with the profile offsets (and
            // keep a kinematic correction installed by the calibration)
            let corr = self.arm_model.correction().copied();
            self.arm_model = crate::chain::ArmModel::rebot_dev_arm(self.builtin_model_offsets()?).with_correction(corr.as_ref())?;
        }
        if self.uses_urdf() != self.arm_model.chain().is_some() {
            return Err("kinematics / gravity_model \"Urdf\" needs a loaded URDF chain (ArmConfig::load_arm_model)".into());
        }
        if self.kinematics == Some(KinematicsModel::RebotDevArm) && self.dof != 7 {
            return Err("kinematics requires dof == 7 (6 arm joints + gripper)".into());
        }
        if self
            .power_budget
            .as_ref()
            .is_some_and(|b| b.enabled && b.static_admission_fraction.is_some())
            && self.dof < self.arm_dof()
        {
            return Err(format!(
                "power_budget static_admission_fraction requires dof ({}) >= arm_model dof ({})",
                self.dof,
                self.arm_dof()
            ));
        }
        if let Some(g) = self.gripper_joint {
            if g >= self.dof || g < self.arm_dof() {
                return Err(format!("gripper_joint {g} must be an index in {}..{} (after the arm joints)", self.arm_dof(), self.dof));
            }
        }
        if self.uses_urdf() && (self.dof < self.arm_dof() || self.dof > self.arm_dof() + 1) {
            return Err(format!("the URDF chain has {} joints; dof must be {} or {} (with a gripper)", self.arm_dof(), self.arm_dof(), self.arm_dof() + 1));
        }
        if self.kinematics.is_some() || self.gripper_joint.is_some() {
            let valid = (self.gripper_index().is_none() && self.dof == self.arm_dof())
                || (self.gripper_index() == Some(self.arm_dof()) && self.dof == self.arm_dof() + 1);
            if !valid {
                return Err(format!(
                    "Invalid joint layout: arm has {} joints (dof {}), expected either {} arm joints (no gripper) or {} arm joints + gripper at index {}",
                    self.arm_dof(), self.dof, self.arm_dof(), self.arm_dof(), self.arm_dof()
                ));
            }
        }
        if let Some(jt) = &self.joint_tracking {
            let checked = jt.validate(self.arm_dof(), self.dof, self.gripper_index());
            #[cfg(not(target_arch = "wasm32"))]
            let checked = checked.and_then(|()| crate::mit::validate_profile(self, jt));
            match checked {
                Ok(()) => {}
                Err(e) if jt.enabled => return Err(e),
                // A disabled block is never evaluated: like a profile without one (before joint
                // tracking existed), it does not reject the profile.
                Err(e) => tracing::warn!("joint_tracking is disabled and invalid (ignored): {e}"),
            }
        }
        if let Some(ws) = &self.workspace {
            ws.validate()?;
            for (i, c) in ws.link_capsules.iter().enumerate() {
                if self.arm_model.resolve_frame(&c.frame).is_none() {
                    return Err(format!(
                        "Invalid workspace policy: link_capsules[{i}] ('{}') unknown frame '{}'",
                        c.id, c.frame
                    ));
                }
            }
        }
        let cam = &self.camera_mount;
        if !cam.rot_deg.is_finite() || !cam.tilt_deg.is_finite()
            || cam.offset_m.is_some_and(|o| o.iter().any(|v| !v.is_finite())) {
            return Err("Invalid camera mount".into());
        }
        if let Some(q) = &cam.q_end_cam { unit_quaternion(q)?; }
        if let Some(g) = &self.gripper_policy {
            let lim = self.gripper_index().and_then(|idx| self.limits.get(idx));
            if lim.is_none() {
                return Err("Invalid gripper policy (open/closed inside the gripper joint limits, 0 <= squeeze_rad <= 0.5)".into());
            }
            #[cfg(not(target_arch = "wasm32"))]
            let max_w = self.grasp.as_ref().map(|gr| gr.max_grasp_width_m);
            #[cfg(target_arch = "wasm32")]
            let max_w = crate::tool::baseline_grasp_limits(self).0;
            validate_effective_gripper_policy(g, lim, max_w)?;
        }
        // without a gripper joint the block is ignored (gripper_drive_from_profile)
        if let Some(g) = &self.damiao_gripper { g.validate()?; }
        if let Some(ranges) = &self.damiao_ranges {
            let ok = |x: f32| x.is_finite() && x > 0.0;
            if ranges.len() != self.dof || !ranges.iter().all(|r| ok(r.p_max) && ok(r.v_max) && ok(r.t_max)) {
                return Err(format!("damiao_ranges needs {} entries with positive finite p_max / v_max / t_max", self.dof));
            }
        }
        if let Some(gc) = &self.gravity_comp {
            if !self.six_plus_gripper() || self.gravity_model.is_none() {
                return Err("gravity_comp requires dof == 7 and a gravity_model".into());
            }
            gc.validate()?;
            if let Some(ranges) = &self.damiao_ranges {
                if let Some(i) = (0..6).find(|&i| gc.torque_limits_nm[i] > ranges[i].t_max) {
                    return Err(format!("gravity_comp torque_limits_nm[{i}] exceeds the joint's TMAX {}", ranges[i].t_max));
                }
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(g) = &self.grasp { g.validate().map_err(|e| format!("Invalid grasp setup: {e}"))?; }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(d) = &self.vision_detectors { d.validate()?; }
        if let Some(policy) = &self.resting_pose {
            if policy.position_tolerances.len() < self.resting_arm_joints() {
                return Err(format!("resting_pose.position_tolerances needs a value for each of the {} arm joints", self.resting_arm_joints()));
            }
            if policy.position_tolerances.is_empty() || policy.position_tolerances.len() > self.dof
                || policy.position_tolerances.iter().any(|v| !v.is_finite() || *v <= 0.0)
                || !policy.max_total_deviation.is_finite() || policy.max_total_deviation <= 0.0
                || !policy.max_velocity.is_finite() || policy.max_velocity <= 0.0
                || policy.joint_max_velocities.len() > self.dof
                || policy.joint_max_velocities.iter().any(|v| !v.is_finite() || *v <= 0.0)
                || policy.support_torque_limits.iter().any(|(i, t)| *i >= self.dof || !t.is_finite() || *t < 0.0)
                || policy.support_load_limits.iter().any(|(i, l)| *i >= self.dof || !l.is_finite() || *l < 0.0) {
                return Err("Invalid resting-pose policy".into());
            }
            let period_ms = 1000u64.div_ceil(u64::from(self.control_frequency_hz.max(1)));
            let margin_ms = (period_ms / 2).max(10);
            let min_age_ms = (period_ms.saturating_mul(2).max(20) + margin_ms).max(40);
            if policy.feedback_max_age_ms.min(100) < min_age_ms {
                return Err(format!("resting_pose.feedback_max_age_ms effective runtime age ({} ms = min({} ms, 100 ms)) must be >= {min_age_ms} ms (40 ms floor and max(2 x {period_ms} ms, 20 ms K=3 span) + {margin_ms} ms jitter margin at {} Hz)", policy.feedback_max_age_ms.min(100), policy.feedback_max_age_ms, self.control_frequency_hz));
            }
            if let Some(pos) = &policy.positions {
                if pos.len() != self.dof || !pos.iter().zip(&self.limits).all(|(p, l)| p.is_finite() && *p >= l.min_position && *p <= l.max_position) { return Err("Invalid resting-pose positions: must match dof, be finite, and stay within joint limits".into()); }
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(ft) = &self.feetech {
            if !(1..=1000).contains(&ft.max_torque_raw) {
                return Err(format!("feetech.max_torque_raw must be 1..=1000, got {}", ft.max_torque_raw));
            }
            if !(1..=1000).contains(&ft.protection_current_raw) {
                return Err(format!("feetech.protection_current_raw must be 1..=1000, got {}", ft.protection_current_raw));
            }
            if let Some(ot) = ft.overload_torque_raw {
                if !(1..=100).contains(&ot) {
                    return Err(format!("feetech.overload_torque_raw must be 1..=100, got {}", ot));
                }
                if ft.joints.is_empty() && self.arm_dof() > 0 && ot < 50 {
                    return Err(format!("feetech.overload_torque_raw must be >= 50 for arm joints, got {}", ot));
                }
            }
            if !ft.joints.is_empty() {
                if ft.joints.len() != self.dof {
                    return Err(format!(
                        "feetech.joints length {} does not match DOF {}",
                        ft.joints.len(), self.dof
                    ));
                }
                let mut ids = std::collections::HashSet::new();
                for (i, j) in ft.joints.iter().enumerate() {
                    if j.id == 0 || j.id >= 0xFE {
                        return Err(format!("Feetech servo ID {} must be in 1..=253", j.id));
                    }
                    if !ids.insert(j.id) {
                        return Err(format!(
                            "Duplicate Feetech servo ID {} at joint index {}",
                            j.id, i
                        ));
                    }
                    if j.zero_step > 4095 {
                        return Err(format!("Feetech joint {} zero_step must be <= 4095, got {}", i, j.zero_step));
                    }
                    if !(-2047..=2047).contains(&j.homing_offset_steps) {
                        return Err(format!("Feetech joint {} homing_offset_steps abs must be <= 2047, got {}", i, j.homing_offset_steps));
                    }
                    if let Some(exp) = j.expected_homing_offset_steps {
                        if !(-2047..=2047).contains(&exp) {
                            return Err(format!("Feetech joint {} expected_homing_offset_steps abs must be <= 2047, got {}", i, exp));
                        }
                    }
                    if let Some(mt) = j.max_torque_raw {
                        if !(1..=1000).contains(&mt) {
                            return Err(format!("Feetech joint {} max_torque_raw must be 1..=1000, got {}", i, mt));
                        }
                    }
                    if let Some(pc) = j.protection_current_raw {
                        if !(1..=1000).contains(&pc) {
                            return Err(format!("Feetech joint {} protection_current_raw must be 1..=1000, got {}", i, pc));
                        }
                    }
                    if let Some(ot) = j.overload_torque_raw.or(ft.overload_torque_raw) {
                        if !(1..=100).contains(&ot) {
                            return Err(format!("Feetech joint {} overload_torque_raw must be 1..=100, got {}", i, ot));
                        }
                        if i < self.arm_dof() && ot < 50 {
                            return Err(format!("Feetech arm joint {} overload_torque_raw must be >= 50, got {}", i, ot));
                        }
                    }
                    let (eff_min, eff_max) = j.effective_range_steps();
                    if eff_min >= eff_max || eff_max > 4095 {
                        return Err(format!(
                            "Invalid Feetech step range [{}, {}] for servo ID {} at joint {}",
                            eff_min, eff_max, j.id, i
                        ));
                    }
                }
            }
        }
        self.validate_rsfs_profile_sections()?;
        for (i, lim) in self.limits.iter().enumerate() {
            if !lim.min_position.is_finite() || !lim.max_position.is_finite() || lim.min_position >= lim.max_position {
                return Err(format!("Joint {} min position >= max position", i));
            }
            if let Some(pmin) = lim.planning_min_position {
                if !pmin.is_finite() {
                    return Err(format!("Joint {} planning_min_position must be finite", i));
                }
                if check_planning_against_hard && (pmin < lim.min_position || pmin > lim.max_position) {
                    return Err(format!(
                        "Joint {} planning_min_position ({}) must be within [{}, {}]",
                        i, pmin, lim.min_position, lim.max_position
                    ));
                }
            }
            if let Some(pmax) = lim.planning_max_position {
                if !pmax.is_finite() {
                    return Err(format!("Joint {} planning_max_position must be finite", i));
                }
                if check_planning_against_hard && (pmax < lim.min_position || pmax > lim.max_position) {
                    return Err(format!(
                        "Joint {} planning_max_position ({}) must be within [{}, {}]",
                        i, pmax, lim.min_position, lim.max_position
                    ));
                }
            }
            if let (Some(pmin), Some(pmax)) = (lim.planning_min_position, lim.planning_max_position) {
                if pmin >= pmax {
                    return Err(format!("Joint {} planning_min_position >= planning_max_position", i));
                }
            }
            if check_planning_against_hard && lim.effective_planning_range().is_none() {
                return Err(format!("Joint {} planning_min_position >= planning_max_position", i));
            }
            if lim.max_velocity <= 0.0 || !lim.max_velocity.is_finite() || lim.max_acceleration <= 0.0 || !lim.max_acceleration.is_finite() {
                return Err(format!("Joint {} max_velocity must be positive finite", i));
            }
        }
        if let (Some(g), Some(dg)) = (self.gripper_index(), &self.damiao_gripper) {
            if dg.mode == DamiaoGripperMode::PosForce {
                if self.limits.get(g).is_some_and(|l| DamiaoGripperDrive::quantize_vel_raw(l.max_velocity) == 0) {
                    return Err(format!(
                        "Joint {g} max_velocity encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                    ));
                }
                if let Some(gp) = &self.gripper_policy {
                    if DamiaoGripperDrive::quantize_vel_raw_f64(gp.close_speed()) == 0 {
                        return Err(
                            "gripper_policy.close_speed_rad_s encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)".into()
                        );
                    }
                }
            }
        }
        if self.home_positions.iter().zip(&self.limits).any(|(p, l)| !p.is_finite() || *p < l.min_position || *p > l.max_position) {
            return Err("Home positions must be finite and within joint limits".into());
        }
        crate::tool::validate_tcp_offset(&self.tcp_offset)?;
        if let Some(pc) = &self.physical_contact_end_m {
            crate::tool::validate_physical_contact_end_m(pc, "physical_contact_end_m")?;
        }
        if let Some(co) = self.contact_opening_m {
            crate::tool::validate_contact_opening_m(f64::from(co), "contact_opening_m")?;
        }
        if self.workspace.is_some()
            || !self.base_check_points_end_m.is_empty()
            || !self.permanent_tool_check_points_end_m.is_empty()
            || !self.transient_payload_check_points_end_m.is_empty()
            || self.tcp_offset != [0.0; 3]
            || self.physical_contact_end_m.is_some()
        {
            self.rebuild_effective_check_points()?;
        }
        if (self.active_tool.id == crate::tool::STOCK_TOOL_ID) != self.active_tool.is_stock {
            return Err("active_tool id 'default' is reserved exclusively for stock configuration".into());
        }
        if !crate::tool::is_valid_tool_kind(&self.active_tool.kind) {
            return Err(format!("active_tool.kind '{}' is invalid", self.active_tool.kind));
        }
        if self.active_tool.is_stock {
            if self.tcp_offset != [0.0; 3]
                || !self.permanent_tool_check_points_end_m.is_empty()
                || self.active_tool.commissioning_required
                || self.active_tool.tcp_offset_m != [0.0; 3]
                || self.active_tool.kind != "gripper"
            {
                return Err("stock active_tool cannot carry non-zero tcp_offset, permanent tool check points, commissioning requirement, or non-gripper kind".into());
            }
            self.active_tool = crate::tool::stock_active_tool_info(self);
            self.dynamics_qualified = true;
        } else {
            if !valid_tool_id(&self.active_tool.id)
                || self.active_tool.schema_version != 1
                || !self.active_tool.config_digest.starts_with("v1:")
                || self.active_tool.config_digest.len() <= 3
                || self.active_tool.tcp_offset_m != self.tcp_offset
            {
                return Err("non-stock active_tool identity must have schema_version=1, valid tool id, 'v1:' config_digest, and matching tcp_offset_m".into());
            }
        }
        self.validate_explicit_vendor()?;
        self.validate_control_mode()?;
        if let Some(si) = &self.servo_identification { si.validate(self.arm_dof(), self.gripper_index())?; }
        Ok(())
    }

    pub(crate) fn has_feetech_config(&self) -> bool {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.feetech.is_some()
        }
        #[cfg(target_arch = "wasm32")]
        {
            false
        }
    }

    fn feetech_joint_step_range(&self, joint: usize) -> Option<[u16; 2]> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.feetech.as_ref().and_then(|ft| ft.joints.get(joint)).map(|jc| {
                let (lo, hi) = jc.effective_range_steps();
                [lo, hi]
            })
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = joint;
            None
        }
    }

    fn feetech_joint_explicit_step_bounds(&self, joint: usize) -> Option<(Option<u16>, Option<u16>)> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.feetech
                .as_ref()
                .and_then(|ft| ft.joints.get(joint))
                .map(|jc| (jc.range_min_steps, jc.range_max_steps))
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = joint;
            None
        }
    }

    fn enabled_mit_tracking_joint(&self, joint: usize) -> bool {
        let Some(jt) = self.joint_tracking.as_ref().filter(|jt| jt.enabled) else {
            return false;
        };
        let arm = self.arm_joint_indices();
        let slots = jt.mit_joint_slots();
        arm.iter()
            .enumerate()
            .any(|(k, &j)| j == joint && slots.contains(&k))
    }

    fn joint_requires_runtime_impedance(&self, joint: usize) -> bool {
        let gc_arm = self.gravity_comp.is_some() && self.arm_joint_indices().contains(&joint);
        gc_arm || self.enabled_mit_tracking_joint(joint)
    }

    /// Compatibility reader for the Damiao gripper drive: returns `damiao_gripper` when set
    /// (with a gripper joint), or translates an explicit `control_mode[gripper]` `PositionForce`
    /// entry when `damiao_gripper` is omitted.
    pub fn effective_damiao_gripper(&self) -> Option<DamiaoGripperDrive> {
        let g = self.gripper_index()?;
        if let Some(dg) = &self.damiao_gripper {
            return Some(dg.clone());
        }
        let entry = self
            .control_mode
            .as_ref()
            .and_then(|entries| entries.get(g))
            .and_then(|e| e.as_ref())?;
        match (&entry.mode, &entry.limits) {
            (MotorControlMode::PositionForce, Some(ModeLimits::PositionForce(pf))) => {
                Some(pf.to_damiao_gripper())
            }
            _ => None,
        }
    }

    fn active_impedance_wire_range(
        &self,
        vendor: VendorBinding,
        joint: usize,
    ) -> Option<(f32, f32, f32)> {
        match vendor {
            VendorBinding::Damiao => Some(
                self.damiao_ranges
                    .as_ref()
                    .and_then(|rs| rs.get(joint))
                    .map_or(
                        (
                            crate::motor_mode::DAMIAO_DEFAULT_P_MAX,
                            crate::motor_mode::DAMIAO_DEFAULT_V_MAX,
                            crate::motor_mode::DAMIAO_DEFAULT_T_MAX,
                        ),
                        |r| (r.p_max, r.v_max, r.t_max),
                    ),
            ),
            VendorBinding::RobStride => Some(self.robstride_wire_range(joint)),
            VendorBinding::Feetech | VendorBinding::FashionStar => None,
        }
    }

    fn runtime_impedance_limits_for(
        &self,
        vendor: VendorBinding,
        joint: usize,
        runtime_modes: &[MotorControlMode],
    ) -> Option<ImpedanceLimits> {
        if !runtime_modes.contains(&MotorControlMode::Impedance) {
            return None;
        }
        let (p_max, v_max, t_max) = self.active_impedance_wire_range(vendor, joint)?;
        Some(ImpedanceLimits {
            p_max,
            v_max,
            t_max,
            kp_max: crate::motor_mode::IMPEDANCE_WIRE_KP_MAX,
            kd_max: crate::motor_mode::IMPEDANCE_WIRE_KD_MAX,
            effort_limit_nm: None,
        })
    }

    fn validate_impedance_policy_compatibility(
        &self,
        joint: usize,
        imp: &ImpedanceLimits,
    ) -> Result<(), String> {
        let eff_cap = imp.effective_effort_limit_nm();
        let arm_indices = self.arm_joint_indices();
        if let Some(gc) = &self.gravity_comp {
            if arm_indices.contains(&joint) {
                if let Some(&t_lim) = gc.torque_limits_nm.get(joint) {
                    if t_lim > eff_cap {
                        return Err(format!(
                            "control_mode[{joint}] impedance effective effort limit ({eff_cap}) is below gravity_comp torque_limits_nm[{joint}] ({t_lim})"
                        ));
                    }
                }
                if let Some(&kp_lim) = gc.hold_kp.get(joint) {
                    if kp_lim > imp.kp_max {
                        return Err(format!(
                            "control_mode[{joint}] impedance kp_max ({}) is below gravity_comp hold_kp[{joint}] ({kp_lim})",
                            imp.kp_max
                        ));
                    }
                }
                if let Some(&kd_lim) = gc.hold_kd.get(joint) {
                    if kd_lim > imp.kd_max {
                        return Err(format!(
                            "control_mode[{joint}] impedance kd_max ({}) is below gravity_comp hold_kd[{joint}] ({kd_lim})",
                            imp.kd_max
                        ));
                    }
                }
            }
        }
        if let Some(jt) = self.joint_tracking.as_ref().filter(|jt| jt.enabled) {
            if let Some(slot) = arm_indices.iter().position(|&j| j == joint) {
                if let Some(jcfg) = jt.joints.get(slot) {
                    if jcfg.strategy == crate::tracking::TrackingStrategy::Mit {
                        if jcfg.effort_limit_nm > eff_cap {
                            return Err(format!(
                                "control_mode[{joint}] impedance effective effort limit ({eff_cap}) is below joint_tracking.joints[{slot}].effort_limit_nm ({})",
                                jcfg.effort_limit_nm
                            ));
                        }
                        if jcfg.kp > imp.kp_max {
                            return Err(format!(
                                "control_mode[{joint}] impedance kp_max ({}) is below joint_tracking.joints[{slot}].kp ({})",
                                imp.kp_max, jcfg.kp
                            ));
                        }
                        if jcfg.kd > imp.kd_max {
                            return Err(format!(
                                "control_mode[{joint}] impedance kd_max ({}) is below joint_tracking.joints[{slot}].kd ({})",
                                imp.kd_max, jcfg.kd
                            ));
                        }
                        if let Some(hkp) = jcfg.hold_kp {
                            if hkp > imp.kp_max {
                                return Err(format!(
                                    "control_mode[{joint}] impedance kp_max ({}) is below joint_tracking.joints[{slot}].hold_kp ({hkp})",
                                    imp.kp_max
                                ));
                            }
                        }
                        if let Some(hkd) = jcfg.hold_kd {
                            if hkd > imp.kd_max {
                                return Err(format!(
                                    "control_mode[{joint}] impedance kd_max ({}) is below joint_tracking.joints[{slot}].hold_kd ({hkd})",
                                    imp.kd_max
                                ));
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Single-authority validator for one **explicit** `control_mode[joint]` declaration bound
    /// to a concrete [`VendorBinding`]. Omitted slots keep legacy acceptance rules untouched.
    fn validate_explicit_joint_for_vendor(
        &self,
        vendor: VendorBinding,
        joint: usize,
        mode: MotorControlMode,
        limits: &ModeLimits,
        runtime_modes: &[MotorControlMode],
    ) -> Result<(), String> {
        if !vendor.supports_mode(mode) {
            return Err(format!(
                "control_mode[{joint}]: vendor '{vendor}' does not support control mode '{mode}'"
            ));
        }
        if limits.mode() != mode {
            return Err(format!(
                "control_mode[{joint}]: limits for '{}' do not match mode '{mode}'",
                limits.mode()
            ));
        }
        limits
            .validate()
            .map_err(|e| format!("control_mode[{joint}]: {e}"))?;

        for &rt in runtime_modes {
            if !vendor.supports_runtime_switch(mode, rt) {
                return Err(format!(
                    "control_mode[{joint}]: vendor '{vendor}' does not support runtime switch '{mode}' -> '{rt}'"
                ));
            }
        }

        // Joint-role capability checks for Damiao: POS_FORCE is gripper-only; MIT / runtime
        // Impedance transitions are arm-joint-only (never on the gripper joint).
        if vendor == VendorBinding::Damiao {
            let is_gripper = Some(joint) == self.gripper_index();
            if mode == MotorControlMode::PositionForce && !is_gripper {
                return Err(format!(
                    "control_mode[{joint}]: Damiao position_force is only supported on the gripper joint"
                ));
            }
            if is_gripper
                && (mode == MotorControlMode::Impedance
                    || runtime_modes.contains(&MotorControlMode::Impedance))
            {
                return Err(format!(
                    "control_mode[{joint}]: Damiao impedance / runtime MIT transition is only supported on arm joints, not the gripper joint"
                ));
            }
        }

        let jl = self
            .limits
            .get(joint)
            .ok_or_else(|| format!("control_mode[{joint}]: missing joint limits entry"))?;

        match (vendor, limits) {
            (VendorBinding::Damiao, ModeLimits::PositionVelocity(pv)) => {
                let (wire_p_max, wire_v_max, _) = self
                    .active_impedance_wire_range(VendorBinding::Damiao, joint)
                    .unwrap();
                if pv.max_velocity_rad_s > wire_v_max {
                    return Err(format!(
                        "control_mode[{joint}] position_velocity.max_velocity_rad_s ({}) exceeds Damiao wire v_max ({wire_v_max})",
                        pv.max_velocity_rad_s
                    ));
                }
                if jl.min_position < -wire_p_max || jl.max_position > wire_p_max {
                    return Err(format!(
                        "control_mode[{joint}]: joint position range [{}, {}] exceeds Damiao wire p_max +/-{wire_p_max}",
                        jl.min_position, jl.max_position
                    ));
                }
            }
            (VendorBinding::Damiao, ModeLimits::Impedance(imp)) => {
                let (wire_p, wire_v, wire_t) = self
                    .active_impedance_wire_range(VendorBinding::Damiao, joint)
                    .unwrap();
                if (wire_p - imp.p_max).abs() > 1e-5
                    || (wire_v - imp.v_max).abs() > 1e-5
                    || (wire_t - imp.t_max).abs() > 1e-5
                {
                    return Err(format!(
                        "control_mode[{joint}] impedance wire range ({}/{}/{}) conflicts with active Damiao wire mapping ({wire_p}/{wire_v}/{wire_t})",
                        imp.p_max, imp.v_max, imp.t_max
                    ));
                }
                if jl.min_position < -imp.p_max || jl.max_position > imp.p_max {
                    return Err(format!(
                        "control_mode[{joint}]: joint position range [{}, {}] exceeds impedance wire p_max +/-{}",
                        jl.min_position, jl.max_position, imp.p_max
                    ));
                }
                self.validate_impedance_policy_compatibility(joint, imp)?;
            }
            (VendorBinding::Damiao, ModeLimits::PositionForce(_pf)) => {
                let (wire_p_max, _, _) = self
                    .active_impedance_wire_range(VendorBinding::Damiao, joint)
                    .unwrap();
                if jl.min_position < -wire_p_max || jl.max_position > wire_p_max {
                    return Err(format!(
                        "control_mode[{joint}]: joint position range [{}, {}] exceeds Damiao wire p_max +/-{wire_p_max}",
                        jl.min_position, jl.max_position
                    ));
                }
                if DamiaoGripperDrive::quantize_vel_raw(jl.max_velocity) == 0 {
                    return Err(format!(
                        "control_mode[{joint}]: joint max_velocity encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                    ));
                }
                let gp = self.gripper_policy.as_ref().ok_or_else(|| {
                    format!(
                        "control_mode[{joint}] (position_force) on gripper joint requires gripper_policy (closed_rad / open_rad)"
                    )
                })?;
                if DamiaoGripperDrive::quantize_vel_raw_f64(gp.close_speed()) == 0 {
                    return Err(
                        "gripper_policy.close_speed_rad_s encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                            .into(),
                    );
                }
            }
            (VendorBinding::Feetech, ModeLimits::Position(pos)) => {
                if pos.interval_ms.is_some() || pos.power_limit.is_some() {
                    return Err(format!(
                        "control_mode[{joint}]: Feetech position mode does not support interval_ms / power_limit"
                    ));
                }
                if let Some([lo, hi]) = pos.step_range {
                    if let Some((exp_min, exp_max)) = self.feetech_joint_explicit_step_bounds(joint)
                    {
                        if exp_min.is_some_and(|m| m != lo) || exp_max.is_some_and(|m| m != hi) {
                            return Err(format!(
                                "control_mode[{joint}] position.step_range [{lo}, {hi}] conflicts with feetech.joints[{joint}]"
                            ));
                        }
                    }
                }
            }
            (VendorBinding::RobStride, ModeLimits::Impedance(imp)) => {
                let (wire_p, wire_v, wire_t) = self
                    .active_impedance_wire_range(VendorBinding::RobStride, joint)
                    .unwrap();
                if (wire_p - imp.p_max).abs() > 1e-5
                    || (wire_v - imp.v_max).abs() > 1e-5
                    || (wire_t - imp.t_max).abs() > 1e-5
                {
                    return Err(format!(
                        "control_mode[{joint}] impedance wire range ({}/{}/{}) conflicts with active RobStride wire mapping ({wire_p}/{wire_v}/{wire_t})",
                        imp.p_max, imp.v_max, imp.t_max
                    ));
                }
                if jl.min_position < -imp.p_max || jl.max_position > imp.p_max {
                    return Err(format!(
                        "control_mode[{joint}]: joint position range [{}, {}] exceeds RobStride wire p_max +/-{}",
                        jl.min_position, jl.max_position, imp.p_max
                    ));
                }
                self.validate_impedance_policy_compatibility(joint, imp)?;
            }
            (VendorBinding::FashionStar, ModeLimits::Position(pos)) => {
                if pos.step_range.is_some() {
                    return Err(format!(
                        "control_mode[{joint}]: FashionStar position mode uses 0.1 deg angle commands and does not accept step_range"
                    ));
                }
                let max_rad = crate::motor_mode::FASHIONSTAR_MAX_ANGLE_RAD;
                if jl.min_position < -max_rad || jl.max_position > max_rad {
                    return Err(format!(
                        "control_mode[{joint}]: joint position range [{}, {}] exceeds FashionStar wire angle span +/-{max_rad:.3} rad",
                        jl.min_position, jl.max_position
                    ));
                }
            }
            _ => {
                return Err(format!(
                    "control_mode[{joint}]: unsupported vendor/mode pair ('{vendor}', '{mode}')"
                ));
            }
        }
        Ok(())
    }

    /// Vendor-agnostic shape and cross-section checks for `control_mode`.
    /// Returns the single explicit `VendorBinding` if any joint declared one.
    fn validate_control_mode_shape(&self) -> Result<Option<VendorBinding>, String> {
        let Some(entries) = &self.control_mode else {
            return Ok(None);
        };
        if entries.len() != self.dof {
            return Err(format!(
                "control_mode length {} does not match DOF {}",
                entries.len(),
                self.dof
            ));
        }
        if self.limits.len() != self.dof {
            return Err(format!(
                "Limits length {} does not match DOF {}",
                self.limits.len(),
                self.dof
            ));
        }
        let mut explicit_vendor: Option<VendorBinding> = None;
        for (i, slot) in entries.iter().enumerate() {
            let Some(entry) = slot else {
                continue;
            };
            if let Some(v) = entry.vendor {
                if let Some(first) = explicit_vendor {
                    if first != v {
                        return Err(format!(
                            "control_mode[{i}] vendor '{v}' conflicts with earlier vendor '{first}'"
                        ));
                    }
                } else {
                    explicit_vendor = Some(v);
                }
            }

            let resolved_limits = match &entry.limits {
                None if entry.mode == MotorControlMode::Position => {
                    ModeLimits::Position(PositionLimits::default())
                }
                None => {
                    return Err(format!(
                        "control_mode[{i}] ({}): missing mode-specific limits",
                        entry.mode
                    ));
                }
                Some(lim) => {
                    if lim.mode() != entry.mode {
                        return Err(format!(
                            "control_mode[{i}]: limits for '{}' do not match mode '{}'",
                            lim.mode(),
                            entry.mode
                        ));
                    }
                    lim.validate()
                        .map_err(|e| format!("control_mode[{i}]: {e}"))?;
                    lim.clone()
                }
            };

            if let Some(rt_modes) = &entry.runtime_modes {
                for (k, &m) in rt_modes.iter().enumerate() {
                    if m == entry.mode {
                        return Err(format!(
                            "control_mode[{i}]: runtime_modes must not repeat base mode '{m}'"
                        ));
                    }
                    if rt_modes[..k].contains(&m) {
                        return Err(format!(
                            "control_mode[{i}]: duplicate runtime_mode '{m}'"
                        ));
                    }
                }
            }

            // Mode-level shape checks independent of vendor.
            let jl = &self.limits[i];
            match &resolved_limits {
                ModeLimits::Position(_) | ModeLimits::PositionVelocity(_) => {}
                ModeLimits::Impedance(imp) => {
                    if jl.min_position < -imp.p_max || jl.max_position > imp.p_max {
                        return Err(format!(
                            "control_mode[{i}]: joint position range [{}, {}] exceeds impedance wire p_max +/-{}",
                            jl.min_position, jl.max_position, imp.p_max
                        ));
                    }
                    self.validate_impedance_policy_compatibility(i, imp)?;
                }
                ModeLimits::PositionForce(_) => {
                    if DamiaoGripperDrive::quantize_vel_raw(jl.max_velocity) == 0 {
                        return Err(format!(
                            "control_mode[{i}]: joint max_velocity encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                        ));
                    }
                    if Some(i) == self.gripper_index() {
                        let gp = self.gripper_policy.as_ref().ok_or_else(|| {
                            format!(
                                "control_mode[{i}] (position_force) on gripper joint requires gripper_policy (closed_rad / open_rad)"
                            )
                        })?;
                        if DamiaoGripperDrive::quantize_vel_raw_f64(gp.close_speed()) == 0 {
                            return Err(
                                "gripper_policy.close_speed_rad_s encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                                    .into(),
                            );
                        }
                    }
                }
            }

            // Conflict check with legacy `damiao_gripper` block on the gripper joint.
            if Some(i) == self.gripper_index() {
                if let Some(dg) = &self.damiao_gripper {
                    let expected = match dg.mode {
                        DamiaoGripperMode::PosForce => MotorControlMode::PositionForce,
                        DamiaoGripperMode::PosVel => MotorControlMode::PositionVelocity,
                    };
                    if entry.mode != expected {
                        return Err(format!(
                            "control_mode[{i}] ('{}') conflicts with damiao_gripper.mode ('{expected}')",
                            entry.mode
                        ));
                    }
                    if let ModeLimits::PositionForce(pf) = &resolved_limits {
                        let opt_f32_eq = |a: Option<f32>, b: Option<f32>| match (a, b) {
                            (None, None) => true,
                            (Some(x), Some(y)) => (x - y).abs() <= 1e-5,
                            _ => false,
                        };
                        if pf.current_ceiling_raw != dg.current_ceiling_raw
                            || (pf.close_speed_rad_s - dg.close_speed_rad_s).abs() > 1e-5
                            || pf.calibrated != dg.calibrated
                            || !opt_f32_eq(pf.ceiling_torque_nm, dg.ceiling_torque_nm)
                            || pf.torque_reference != dg.torque_reference
                            || pf.feedback_stale_fault_ms != dg.feedback_stale_fault_ms
                        {
                            return Err(format!(
                                "control_mode[{i}] position_force limits conflict with damiao_gripper"
                            ));
                        }
                    }
                }
            }

            // Conflict check with runtime MIT transitions (`gravity_comp` / enabled MIT `joint_tracking`).
            if self.joint_requires_runtime_impedance(i) && entry.mode != MotorControlMode::Impedance
            {
                if let Some(rt) = &entry.runtime_modes {
                    if !rt.contains(&MotorControlMode::Impedance) {
                        return Err(format!(
                            "control_mode[{i}] forbids runtime impedance required by gravity_comp / MIT joint_tracking"
                        ));
                    }
                }
            }
        }
        Ok(explicit_vendor)
    }

    /// Validate optional per-joint `control_mode` declarations.
    ///
    /// Runs vendor-agnostic shape checks and, whenever a vendor binding is explicitly declared
    /// or inferred from profile sections, delegates directly to [`Self::resolve_control_modes`]
    /// so `validate()` and follower resolution share one authoritative rule set.
    pub fn validate_control_mode(&self) -> Result<(), String> {
        let explicit_vendor = self.validate_control_mode_shape()?;
        if self.control_mode.is_none() {
            return Ok(());
        }
        if let Some(vendor) = explicit_vendor.or_else(|| self.infer_vendor_binding()) {
            let _ = self.resolve_control_modes(vendor)?;
        }
        Ok(())
    }

    /// Translate one omitted joint slot from legacy profile settings for `vendor`, preserving
    /// legacy acceptance rules.
    fn resolve_omitted_joint(
        &self,
        vendor: VendorBinding,
        joint: usize,
    ) -> Result<ResolvedJointMode, String> {
        let gripper_idx = self.gripper_index();
        let (mode, limits, runtime_modes) = match vendor {
            VendorBinding::Damiao => {
                if Some(joint) == gripper_idx {
                    if let Some(dg) = &self.damiao_gripper {
                        match dg.mode {
                            DamiaoGripperMode::PosForce => {
                                let gp = self.gripper_policy.as_ref().ok_or_else(|| {
                                    "damiao_gripper pos_force needs gripper_policy (closed_rad / open_rad)"
                                        .to_string()
                                })?;
                                if DamiaoGripperDrive::quantize_vel_raw_f64(gp.close_speed()) == 0 {
                                    return Err(
                                        "gripper_policy.close_speed_rad_s encodes to 0 on the pos-force wire (must quantize to >= 0.01 rad/s)"
                                            .into(),
                                    );
                                }
                                (
                                    MotorControlMode::PositionForce,
                                    ModeLimits::PositionForce(
                                        PositionForceLimits::from_damiao_gripper(dg),
                                    ),
                                    Vec::new(),
                                )
                            }
                            DamiaoGripperMode::PosVel => (
                                MotorControlMode::PositionVelocity,
                                ModeLimits::PositionVelocity(
                                    PositionVelocityLimits::damiao_default(),
                                ),
                                Vec::new(),
                            ),
                        }
                    } else {
                        (
                            MotorControlMode::PositionVelocity,
                            ModeLimits::PositionVelocity(PositionVelocityLimits::damiao_default()),
                            Vec::new(),
                        )
                    }
                } else {
                    let rt = if self.joint_requires_runtime_impedance(joint) {
                        vec![MotorControlMode::Impedance]
                    } else {
                        Vec::new()
                    };
                    (
                        MotorControlMode::PositionVelocity,
                        ModeLimits::PositionVelocity(PositionVelocityLimits::damiao_default()),
                        rt,
                    )
                }
            }
            VendorBinding::Feetech => (
                MotorControlMode::Position,
                ModeLimits::Position(PositionLimits {
                    step_range: self.feetech_joint_step_range(joint),
                    ..PositionLimits::default()
                }),
                Vec::new(),
            ),
            VendorBinding::RobStride => (
                MotorControlMode::Impedance,
                ModeLimits::Impedance(self.robstride_joint_impedance_limits(joint)),
                Vec::new(),
            ),
            VendorBinding::FashionStar => {
                let (interval_ms, power_limit) = self.fashionstar_joint_output_params(joint);
                (
                    MotorControlMode::Position,
                    ModeLimits::Position(PositionLimits {
                        interval_ms: Some(interval_ms),
                        power_limit: Some(power_limit),
                        ..PositionLimits::default()
                    }),
                    Vec::new(),
                )
            }
        };
        let runtime_impedance_limits =
            self.runtime_impedance_limits_for(vendor, joint, &runtime_modes);
        Ok(ResolvedJointMode {
            joint,
            vendor: Some(vendor),
            mode,
            limits,
            runtime_modes,
            runtime_impedance_limits,
        })
    }

    /// Resolve every joint's effective control mode, typed limits, and permitted runtime
    /// transitions for a concrete hardware [`VendorBinding`].
    ///
    /// Omitted `control_mode` entries translate to today's exact behaviour and acceptance rules
    /// (including `damiao_gripper` compatibility and existing runtime MIT transitions).
    /// Explicit entries are checked by the single-authority vendor validator.
    pub fn resolve_control_modes(
        &self,
        vendor: VendorBinding,
    ) -> Result<Vec<ResolvedJointMode>, String> {
        let explicit_vendor = self.validate_control_mode_shape()?;
        if let Some(v) = explicit_vendor {
            if v != vendor {
                return Err(format!(
                    "control_mode vendor '{v}' conflicts with follower vendor '{vendor}'"
                ));
            }
        }
        self.validate_vendor_profile_sections(vendor)?;
        if self.limits.len() != self.dof {
            return Err(format!(
                "Limits length {} does not match DOF {}",
                self.limits.len(),
                self.dof
            ));
        }

        let mut out = Vec::with_capacity(self.dof);

        for i in 0..self.dof {
            let explicit = self
                .control_mode
                .as_ref()
                .and_then(|v| v.get(i))
                .and_then(|e| e.as_ref());

            if let Some(entry) = explicit {
                let lim = match (&entry.limits, vendor) {
                    (Some(ModeLimits::Position(p)), VendorBinding::Feetech) => {
                        let mut merged = p.clone();
                        if merged.step_range.is_none() {
                            merged.step_range = self.feetech_joint_step_range(i);
                        }
                        ModeLimits::Position(merged)
                    }
                    (Some(ModeLimits::Position(p)), VendorBinding::FashionStar) => {
                        let (def_interval, def_power) = self.fashionstar_joint_output_params(i);
                        let mut merged = p.clone();
                        if merged.interval_ms.is_none() { merged.interval_ms = Some(def_interval); }
                        if merged.power_limit.is_none() { merged.power_limit = Some(def_power); }
                        ModeLimits::Position(merged)
                    }
                    (Some(l), _) => l.clone(),
                    (None, VendorBinding::Feetech) if entry.mode == MotorControlMode::Position => {
                        ModeLimits::Position(PositionLimits {
                            step_range: self.feetech_joint_step_range(i),
                            ..PositionLimits::default()
                        })
                    }
                    (None, VendorBinding::FashionStar) if entry.mode == MotorControlMode::Position => {
                        let (interval_ms, power_limit) = self.fashionstar_joint_output_params(i);
                        ModeLimits::Position(PositionLimits { interval_ms: Some(interval_ms), power_limit: Some(power_limit), ..PositionLimits::default() })
                    }
                    (None, _) if entry.mode == MotorControlMode::Position => {
                        ModeLimits::Position(PositionLimits::default())
                    }
                    (None, _) => {
                        return Err(format!(
                            "control_mode[{i}] ({}): missing mode-specific limits",
                            entry.mode
                        ));
                    }
                };
                let rt = match &entry.runtime_modes {
                    Some(rt) => rt.clone(),
                    None => {
                        if vendor == VendorBinding::Damiao
                            && entry.mode == MotorControlMode::PositionVelocity
                            && self.joint_requires_runtime_impedance(i)
                        {
                            vec![MotorControlMode::Impedance]
                        } else {
                            Vec::new()
                        }
                    }
                };
                self.validate_explicit_joint_for_vendor(vendor, i, entry.mode, &lim, &rt)?;
                if self.joint_requires_runtime_impedance(i)
                    && entry.mode != MotorControlMode::Impedance
                    && !rt.contains(&MotorControlMode::Impedance)
                {
                    return Err(format!(
                        "control_mode[{i}]: vendor '{vendor}' / mode '{}' cannot satisfy runtime impedance required by gravity_comp / MIT joint_tracking",
                        entry.mode
                    ));
                }
                let runtime_impedance_limits =
                    self.runtime_impedance_limits_for(vendor, i, &rt);
                out.push(ResolvedJointMode {
                    joint: i,
                    vendor: Some(vendor),
                    mode: entry.mode,
                    limits: lim,
                    runtime_modes: rt,
                    runtime_impedance_limits,
                });
            } else {
                out.push(self.resolve_omitted_joint(vendor, i)?);
            }
        }

        Ok(out)
    }

    /// Resolve per-joint control modes for a CLI `--follower` name (`rebot-dm`, `rebot-rs`,
    /// `so-arm101`, `so-arm100`, `fashionstar`, `star-arm102`, `sim`, `mock`).
    pub fn resolve_control_modes_for_follower(
        &self,
        follower: &str,
    ) -> Result<Vec<ResolvedJointMode>, String> {
        if let Some(vendor) = VendorBinding::from_follower_name(follower) {
            return self.resolve_control_modes(vendor);
        }
        if matches!(follower, "sim" | "mock") {
            let explicit_vendor = self.validate_control_mode_shape()?;
            if let Some(vendor) = explicit_vendor.or_else(|| self.infer_vendor_binding()) {
                return self.resolve_control_modes(vendor);
            }
            let mut out = Vec::with_capacity(self.dof);
            for i in 0..self.dof {
                let explicit = self
                    .control_mode
                    .as_ref()
                    .and_then(|v| v.get(i))
                    .and_then(|e| e.as_ref());
                if let Some(entry) = explicit {
                    let lim = match &entry.limits {
                        Some(l) => l.clone(),
                        None => ModeLimits::Position(PositionLimits::default()),
                    };
                    out.push(ResolvedJointMode {
                        joint: i,
                        vendor: entry.vendor,
                        mode: entry.mode,
                        limits: lim,
                        runtime_modes: entry.runtime_modes.clone().unwrap_or_default(),
                        runtime_impedance_limits: None,
                    });
                } else {
                    out.push(ResolvedJointMode {
                        joint: i,
                        vendor: None,
                        mode: MotorControlMode::Position,
                        limits: ModeLimits::Position(PositionLimits::default()),
                        runtime_modes: Vec::new(),
                        runtime_impedance_limits: None,
                    });
                }
            }
            return Ok(out);
        }
        Err(format!("Unknown follower model: {follower}"))
    }

    /// Step-1 startup guard called before opening any hardware transport (`src/main.rs`).
    ///
    /// Resolves per-joint control modes for `follower` and, when a real hardware follower has
    /// explicit `control_mode` entries, verifies that every declared mode, limit set, and
    /// runtime transition matches what the unmigrated Step-1 driver path will actually apply.
    /// Fails closed if an explicit declaration would be silently ignored on hardware (e.g.
    /// removing `damiao_gripper` and declaring J7 `position_force` solely in `control_mode`).
    pub fn validate_step1_driver_parity(
        &self,
        follower: &str,
    ) -> Result<Vec<ResolvedJointMode>, String> {
        let declared = self.resolve_control_modes_for_follower(follower)?;
        let Some(vendor) = VendorBinding::from_follower_name(follower) else {
            return Ok(declared);
        };
        let has_explicit = self
            .control_mode
            .as_ref()
            .is_some_and(|entries| entries.iter().any(Option::is_some));
        if !has_explicit {
            return Ok(declared);
        }
        for (i, resolved) in declared.iter().enumerate() {
            let active = self.resolve_omitted_joint(vendor, i)?;
            if resolved != &active {
                return Err(format!(
                    "control_mode[{i}] diverges from Step-1 driver path for follower '{follower}' (declared '{}', active driver applies '{}'); Step 1 has not migrated src/driver.rs TX paths yet — keep legacy profile fields matching or omit control_mode until Step 2",
                    resolved.mode, active.mode
                ));
            }
        }
        Ok(declared)
    }
}
