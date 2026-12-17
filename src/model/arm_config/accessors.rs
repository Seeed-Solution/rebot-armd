use super::*;

impl ArmConfig {
    /// Maximum age of a queued Damiao CAN TX frame in milliseconds. Defaults to 45 ms.
    pub fn resolved_tx_frame_max_age_ms(&self) -> u64 {
        #[cfg(not(target_arch = "wasm32"))]
        let default_ms = crate::driver::DAMIAO_TX_FRAME_MAX_AGE.as_millis() as u64;
        #[cfg(target_arch = "wasm32")]
        let default_ms = 45;
        self.tx_frame_max_age_ms.unwrap_or(default_ms)
    }

    /// Minimum consecutive deferred control ticks before latching `CAN_TX_STALLED`,
    /// computed as `ceil(frame_max_age / period) + 1`.
    pub fn min_tx_stall_ticks(&self) -> u32 {
        let hz = u64::from(self.control_frequency_hz.max(1));
        let ceil_age_ticks = self.resolved_tx_frame_max_age_ms().saturating_mul(hz).div_ceil(1000);
        (ceil_age_ticks + 1) as u32
    }

    /// Consecutive ticks with a pending CAN TX deferral before latching `CAN_TX_STALLED`.
    /// Defaults to [`Self::min_tx_stall_ticks`] (4 ticks at 50 Hz with the default frame age).
    /// Values below the minimum are rejected by [`Self::validate`] and clamped
    /// at runtime as defense-in-depth.
    pub fn resolved_tx_stall_ticks(&self) -> u32 {
        let min_ticks = self.min_tx_stall_ticks();
        self.tx_stall_ticks.map_or(min_ticks, |ticks| ticks.max(min_ticks))
    }

    /// Effective Damiao per-tick CAN TX start-cutoff (ms): explicit `tx_budget_ms` when set,
    /// otherwise the default `10` ms (`DAMIAO_TX_MAX_DURATION`).
    pub fn resolved_tx_budget_ms(&self) -> u64 {
        self.tx_budget_ms.unwrap_or(10)
    }

    /// Resolved bounded J7 position-force staleness fault limit (ms), clamped as defense-in-depth
    /// to `[MIN_FEEDBACK_STALE_FAULT_MS, MAX_FEEDBACK_STALE_FAULT_MS]` (`200..=450` ms, default
    /// `250` ms).
    pub fn resolved_j7_stale_fault_ms(&self) -> u64 {
        self.damiao_gripper
            .as_ref()
            .map_or(
                DamiaoGripperDrive::DEFAULT_FEEDBACK_STALE_FAULT_MS,
                DamiaoGripperDrive::resolved_feedback_stale_fault_ms,
            )
            .clamp(
                DamiaoGripperDrive::MIN_FEEDBACK_STALE_FAULT_MS,
                DamiaoGripperDrive::MAX_FEEDBACK_STALE_FAULT_MS,
            )
    }

    /// Damiao per-tick CAN TX budget with the profile's start cutoff and frame age limit.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn damiao_tx_budget(&self) -> crate::driver::TxBudget {
        crate::driver::TxBudget {
            max_duration: std::time::Duration::from_millis(self.resolved_tx_budget_ms()),
            frame_max_age: std::time::Duration::from_millis(self.resolved_tx_frame_max_age_ms()),
            ..crate::driver::TxBudget::default()
        }
    }

    /// Convert an `end_link` pose into the active TCP pose (`p_tcp = p_end + R_end * tcp_offset`).
    pub fn end_to_tcp(&self, end: &crate::kinematics::Pose) -> crate::kinematics::Pose {
        if self.tcp_offset == [0.0; 3] {
            return *end;
        }
        crate::kinematics::Pose::new(
            end.r,
            crate::kinematics::add(&end.p, &crate::kinematics::mat_vec(&end.r, &self.tcp_offset)),
        )
    }

    /// Convert a TCP pose into the `end_link` pose (`p_end = p_tcp - R_tcp * tcp_offset`).
    pub fn tcp_to_end(&self, tcp: &crate::kinematics::Pose) -> crate::kinematics::Pose {
        if self.tcp_offset == [0.0; 3] {
            return *tcp;
        }
        crate::kinematics::Pose::new(
            tcp.r,
            crate::kinematics::sub(&tcp.p, &crate::kinematics::mat_vec(&tcp.r, &self.tcp_offset)),
        )
    }

    /// TCP pose from model angles `q`.
    pub fn tcp_pose(&self, q: &[f64; 6]) -> crate::kinematics::Pose {
        self.end_to_tcp(&self.arm_model.fk(q))
    }

    /// TCP pose from armd motor angles `q`.
    pub fn tcp_pose_f32(&self, q: &[f32]) -> Option<crate::kinematics::Pose> {
        self.arm_model.fk_f32(q).map(|end| self.end_to_tcp(&end))
    }

    /// Physical contact point in `end_link` frame for table datum derivation
    /// (`physical_contact_end_m` when set, else `[0, 0, 0]` for stock grippers).
    pub fn effective_physical_contact_end_m(&self) -> Option<[f64; 3]> {
        self.physical_contact_end_m
            .or_else(|| self.active_tool.is_stock.then_some([0.0; 3]))
    }

    /// Collect the deduplicated tool/workspace envelope check points in `end_link` frame (m):
    /// `base_check_points_end_m` (or `workspace.check_points_end_m`), `tcp_offset` (if nonzero),
    /// `physical_contact_end_m` (if non-stock or nonzero), `permanent_tool_check_points_end_m`,
    /// and `transient_payload_check_points_end_m`.
    pub fn effective_tool_envelope_points_end_m(&self) -> Vec<[f32; 3]> {
        let base_slice = if !self.base_check_points_end_m.is_empty() {
            self.base_check_points_end_m.as_slice()
        } else {
            self.workspace
                .as_ref()
                .map(|w| w.check_points_end_m.as_slice())
                .unwrap_or(&[])
        };
        let mut effective: Vec<[f32; 3]> = Vec::new();
        let mut push_unique = |pt: [f32; 3]| {
            if !effective.iter().any(|e| {
                (e[0] - pt[0]).abs() <= 1e-6
                    && (e[1] - pt[1]).abs() <= 1e-6
                    && (e[2] - pt[2]).abs() <= 1e-6
            }) {
                effective.push(pt);
            }
        };
        for &p in base_slice {
            push_unique(p);
        }
        if self.tcp_offset != [0.0; 3] {
            push_unique([
                self.tcp_offset[0] as f32,
                self.tcp_offset[1] as f32,
                self.tcp_offset[2] as f32,
            ]);
        }
        if let Some(pc) = self.physical_contact_end_m {
            if !self.active_tool.is_stock || pc != [0.0; 3] {
                push_unique([pc[0] as f32, pc[1] as f32, pc[2] as f32]);
            }
        }
        for &p in &self.permanent_tool_check_points_end_m {
            push_unique(p);
        }
        for &p in &self.transient_payload_check_points_end_m {
            push_unique(p);
        }
        effective
    }

    /// Recompute `workspace.check_points_end_m` as the deduplicated 4-layer union of
    /// `base_check_points_end_m`, `tcp_offset` (if nonzero), `physical_contact_end_m`,
    /// `permanent_tool_check_points_end_m`, and `transient_payload_check_points_end_m`.
    pub fn rebuild_effective_check_points(&mut self) -> Result<(), String> {
        crate::tool::validate_tcp_offset(&self.tcp_offset)?;
        if let Some(pc) = &self.physical_contact_end_m {
            crate::tool::validate_physical_contact_end_m(pc, "physical_contact_end_m")?;
        }
        let has_pc_layer = self
            .physical_contact_end_m
            .is_some_and(|p| !self.active_tool.is_stock || p != [0.0; 3]);
        let no_extra_layers = self.tcp_offset == [0.0; 3]
            && !has_pc_layer
            && self.permanent_tool_check_points_end_m.is_empty()
            && self.transient_payload_check_points_end_m.is_empty();
        if self.base_check_points_end_m.is_empty() && !no_extra_layers {
            if let Some(ws) = &self.workspace {
                self.base_check_points_end_m = ws.check_points_end_m.clone();
            }
        }
        let ws_base = (self.base_check_points_end_m.is_empty() && no_extra_layers)
            .then(|| self.workspace.as_ref().map(|w| w.check_points_end_m.as_slice()))
            .flatten()
            .unwrap_or(&[]);
        for (label, pts) in [
            ("base_check_points_end_m", if self.base_check_points_end_m.is_empty() { ws_base } else { self.base_check_points_end_m.as_slice() }),
            ("permanent_tool_check_points_end_m", self.permanent_tool_check_points_end_m.as_slice()),
            ("transient_payload_check_points_end_m", self.transient_payload_check_points_end_m.as_slice()),
        ] {
            for (i, p) in pts.iter().enumerate() {
                if !p.iter().all(|v| v.is_finite()) {
                    return Err(format!("{label}[{i}] must be finite"));
                }
                let norm = (f64::from(p[0]).powi(2)
                    + f64::from(p[1]).powi(2)
                    + f64::from(p[2]).powi(2))
                .sqrt();
                if norm > crate::tool::MAX_CHECK_POINT_NORM_M {
                    return Err(format!(
                        "{label}[{i}] norm {norm:.4} m exceeds limit {:.2} m",
                        crate::tool::MAX_CHECK_POINT_NORM_M
                    ));
                }
            }
        }
        if self.base_check_points_end_m.is_empty() && no_extra_layers {
            return Ok(());
        }
        let effective = self.effective_tool_envelope_points_end_m();
        if effective.len() > crate::tool::MAX_EFFECTIVE_CHECK_POINTS {
            return Err(format!(
                "effective check_points_end_m count {} exceeds limit {}",
                effective.len(),
                crate::tool::MAX_EFFECTIVE_CHECK_POINTS
            ));
        }
        if let Some(ws) = self.workspace.as_mut() {
            if effective.is_empty() {
                return Err("effective check_points_end_m cannot be empty".into());
            }
            ws.check_points_end_m = effective;
        }
        Ok(())
    }
    /// Number of arm joints of the kinematic / gravity model (6 for the built-in model).
    pub fn arm_dof(&self) -> usize { self.arm_model.arm_dof() }

    /// Target joint positions for `NormalUnload` (`park`) and resting-pose checks.
    pub fn resting_positions(&self) -> &[f32] {
        self.resting_pose
            .as_ref()
            .and_then(|p| p.positions.as_deref())
            .unwrap_or(&self.home_positions)
    }

    /// Joints the resting-pose position check must cover: every joint before a trailing
    /// gripper (all joints when the gripper is not the last one or there is none).
    pub fn resting_arm_joints(&self) -> usize {
        match self.gripper_index() {
            Some(g) if g + 1 == self.dof => g,
            _ => self.dof,
        }
    }

    /// Index of the gripper joint, if the profile has one.
    pub fn gripper_index(&self) -> Option<usize> {
        self.gripper_joint.or_else(|| (self.dof > self.arm_dof()).then_some(self.arm_dof()))
    }

    /// Arm joints (armd indices below `dof`, not the gripper, at most `arm_dof` of them).
    pub fn arm_joint_indices(&self) -> Vec<usize> {
        let g = self.gripper_index();
        (0..self.dof).filter(|i| Some(*i) != g).take(self.arm_dof()).collect()
    }

    /// [`Self::arm_joint_indices`] without a heap allocation (the control tick's form).
    pub fn arm_joints(&self) -> ArmJoints {
        let g = self.gripper_index();
        ArmJoints::collect_from((0..self.dof).filter(|i| Some(*i) != g).take(self.arm_dof()))
    }

    /// The joint layout the Cartesian action planner, gravity compensation and the gripper
    /// actions use: 6 arm joints followed by the gripper at index 6.
    pub fn six_plus_gripper(&self) -> bool {
        self.dof == 7 && self.arm_dof() == 6 && self.gripper_index() == Some(6)
    }

    /// Whether the configuration supports Cartesian actions with a trailing gripper
    /// (5 or 6 arm joints + gripper at index arm_dof).
    pub fn has_cartesian_with_gripper(&self) -> bool {
        matches!(self.arm_dof(), 5 | 6) && self.gripper_index() == Some(self.arm_dof()) && self.dof == self.arm_dof() + 1
    }

    /// Profile uses the URDF chain for kinematics or gravity.
    pub fn uses_urdf(&self) -> bool {
        self.kinematics == Some(KinematicsModel::Urdf) || self.gravity_model == Some(GravityModel::Urdf)
    }

    /// Read a profile JSON file and build its arm model (`urdf` relative to the file).
    /// The result still needs [`Self::validate`].
    #[cfg(not(target_arch = "wasm32"))]
    pub fn from_profile_file(path: impl AsRef<std::path::Path>) -> Result<Self, String> {
        let path = path.as_ref();
        let file = std::fs::File::open(path).map_err(|e| format!("profile {}: {e}", path.display()))?;
        let mut config: Self = serde_json::from_reader(std::io::BufReader::new(file))
            .map_err(|e| format!("profile {}: {e}", path.display()))?;
        config.load_arm_model(path.parent())?;
        crate::tool::validate_tcp_offset(&config.tcp_offset)?;
        if let Some(pc) = &config.physical_contact_end_m {
            crate::tool::validate_physical_contact_end_m(pc, "physical_contact_end_m")?;
        }
        if let Some(co) = config.contact_opening_m {
            crate::tool::validate_contact_opening_m(f64::from(co), "contact_opening_m")?;
        }
        config.active_tool = crate::tool::stock_active_tool_info(&config);
        config.dynamics_qualified = true;
        Ok(config)
    }

    /// Build [`Self::arm_model`] from `urdf` + `chain` when the profile uses `Urdf`;
    /// `profile_dir` resolves a relative `urdf` path. Call before [`Self::validate`].
    #[cfg(not(target_arch = "wasm32"))]
    pub fn load_arm_model(&mut self, profile_dir: Option<&std::path::Path>) -> Result<(), String> {
        if !self.uses_urdf() {
            if self.urdf.is_some() || self.chain.is_some() {
                return Err("urdf / chain are set but neither kinematics nor gravity_model is \"Urdf\"".into());
            }
            self.arm_model = crate::chain::ArmModel::rebot_dev_arm(self.builtin_model_offsets()?);
            return Ok(());
        }
        let (Some(rel), Some(spec)) = (&self.urdf, &self.chain) else {
            return Err("kinematics / gravity_model \"Urdf\" needs the urdf and chain fields".into());
        };
        if self.model_offsets_rad.is_some() {
            return Err("model_offsets_rad is for the built-in model; a URDF chain sets chain.joints[].offset_rad".into());
        }
        let path = match profile_dir {
            Some(dir) if std::path::Path::new(rel).is_relative() => dir.join(rel),
            _ => std::path::PathBuf::from(rel),
        };
        let bytes = std::fs::read(&path).map_err(|e| format!("urdf {}: {e}", path.display()))?;
        if let Some(expected) = &self.urdf_sha256 {
            let actual = crate::gravity::compute_sha256(&bytes);
            if !actual.eq_ignore_ascii_case(expected) {
                return Err(format!("urdf {}: sha256 {actual} does not match urdf_sha256 {expected}", path.display()));
            }
        }
        let text = std::str::from_utf8(&bytes).map_err(|e| format!("urdf {}: {e}", path.display()))?;
        let chain = crate::chain::KinematicChain::from_urdf_str(text, spec)
            .map_err(|e| format!("urdf {}: {e}", path.display()))?;
        if self.gravity_model == Some(GravityModel::Urdf) && chain.moving_mass() <= 0.0 {
            return Err(format!("urdf {}: gravity_model \"Urdf\" but the chain links have no mass", path.display()));
        }
        self.arm_model = crate::chain::ArmModel::Chain(std::sync::Arc::new(chain));
        Ok(())
    }

    /// Build the arm model without filesystem access. Checks the same model mapping,
    /// optional URDF checksum and mass requirements as native profile loading.
    pub fn init_arm_model_in_memory(&mut self, urdf_xml: Option<&str>) -> Result<(), String> {
        if !self.uses_urdf() {
            if self.urdf.is_some() || self.chain.is_some() {
                return Err("urdf / chain are set but neither kinematics nor gravity_model is \"Urdf\"".into());
            }
            self.arm_model = crate::chain::ArmModel::rebot_dev_arm(self.builtin_model_offsets()?);
            return Ok(());
        }
        let text = urdf_xml.ok_or("URDF XML is required for this profile")?;
        let spec = self.chain.as_ref().ok_or("URDF profile requires chain")?;
        if self.model_offsets_rad.is_some() {
            return Err("model_offsets_rad is for the built-in model; a URDF chain sets chain.joints[].offset_rad".into());
        }
        if let Some(expected) = &self.urdf_sha256 {
            let actual = crate::gravity::compute_sha256(text.as_bytes());
            if !actual.eq_ignore_ascii_case(expected) {
                return Err(format!("urdf: sha256 {actual} does not match urdf_sha256 {expected}"));
            }
        }
        let chain = crate::chain::KinematicChain::from_urdf_str(text, spec)
            .map_err(|e| format!("urdf: {e}"))?;
        if self.gravity_model == Some(GravityModel::Urdf) && chain.moving_mass() <= 0.0 {
            return Err("urdf: gravity_model \"Urdf\" but the chain links have no mass".into());
        }
        self.arm_model = crate::chain::ArmModel::Chain(std::sync::Arc::new(chain));
        Ok(())
    }

    /// Joint angles of `zero_reference` (None without one): URDF angle -> joint angle through the
    /// model map (joint = (urdf - offset) / sign) for the arm joints, other joints as given.
    pub fn zero_reference_home(&self) -> Result<Option<Vec<f32>>, String> {
        let Some(r) = &self.zero_reference else { return Ok(None); };
        if r.positions.len() != self.dof || !r.positions.iter().all(|v| v.is_finite()) {
            return Err(format!("zero_reference.positions needs {} finite values", self.dof));
        }
        let map: Vec<crate::chain::JointMap> = if self.uses_urdf() {
            self.arm_model.joint_map()
        } else {
            self.builtin_model_offsets()?.iter().map(|o| crate::chain::JointMap { sign: 1.0, offset_rad: *o }).collect()
        };
        Ok(Some(r.positions.iter().enumerate().map(|(i, u)| match map.get(i) {
            Some(m) if m.sign != 0.0 => ((u - m.offset_rad) / m.sign) as f32,
            _ => *u as f32,
        }).collect()))
    }

    /// `model_offsets_rad`, or the B601-DM default when absent.
    pub(super) fn builtin_model_offsets(&self) -> Result<[f64; 6], String> {
        match &self.model_offsets_rad {
            None => Ok(crate::kinematics::B601DM_MODEL_OFFSETS_RAD),
            Some(v) if v.len() == 6 && v.iter().all(|o| o.is_finite() && o.abs() <= std::f64::consts::TAU) => {
                Ok(std::array::from_fn(|i| v[i]))
            }
            Some(_) => Err("model_offsets_rad needs 6 finite values in [-2pi, 2pi] (J1..J6)".into()),
        }
    }
}
