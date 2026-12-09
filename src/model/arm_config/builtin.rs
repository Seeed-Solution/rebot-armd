use super::*;

impl ArmConfig {
    /// Factory for reBot Arm B601-DM with 6 arm joints + 1 gripper joint (7 DOF total)
    #[allow(clippy::approx_constant)] // joint limits use the rounded values from the motor profile
    pub fn rebot_dm() -> Self {
        let dof = 7;
        let joint_names = vec![
            "joint_1".to_string(),
            "joint_2".to_string(),
            "joint_3".to_string(),
            "joint_4".to_string(),
            "joint_5".to_string(),
            "joint_6".to_string(),
            "gripper".to_string(),
        ];

        let limits = vec![
            JointLimit::new("joint_1", -3.14159, 3.14159, 2.0, 5.0),
            // On the real B601-DM from folded home (J2 = J3 = 0): +J2 hits a mechanical stop
            // near +0.033 rad and +J3 pushes against the arm near +0.05 rad; keep hard limits
            // symmetric for gravity comp / idle checks / recovery and cap autonomous planning.
            JointLimit::new("joint_2", -2.0944, 2.0944, 2.0, 5.0).with_planning_max(0.03),
            JointLimit::new("joint_3", -2.61799, 2.61799, 2.0, 5.0).with_planning_max(0.04),
            JointLimit::new("joint_4", -3.14159, 3.14159, 3.0, 8.0),
            JointLimit::new("joint_5", -2.0944, 2.0944, 3.0, 8.0),
            JointLimit::new("joint_6", -6.28318, 6.28318, 4.0, 10.0),
            // Measured on hardware 2026-11-06: closed +0.03 rad, mechanical full open -5.87 rad.
            JointLimit::new("gripper", -5.75, 0.10, 2.0, 5.0),
        ];

        // the official convention: the folded rest pose is URDF 0 on every joint, gripper closed
        let zero_reference = ZeroReference::rebot_b601();
        let home_positions = zero_reference.positions.iter().map(|v| *v as f32).collect();

        Self {
            profile_id: Some("rebot_b601dm".to_string()),
            vendor: Some(VendorBinding::Damiao),
            profile_version: ARM_PROFILE_VERSION,
            dof,
            joint_names,
            limits,
            home_positions,
            lease_timeout_ms: 2500,
            max_temperature: 70.0,
            control_frequency_hz: 50,
            resting_pose: Some(RestingPosePolicy::rebot_dm()),
            rest_pose_tolerance_rad: DEFAULT_REST_POSE_TOLERANCE_RAD,
            following_error: FollowingErrorPolicy::default(),
            max_jerk: Some(50.0),
            gravity_model: Some(GravityModel::RebotDevArm),
            planned_max_velocity: Some(0.45),
            // J1-J3 measured trackable at 0.45 rad/s; wrist joints follow faster.
            servo_max_velocity: Some(vec![Some(0.45), Some(0.45), Some(0.45), Some(1.5), Some(1.5), Some(1.5), None]),
            servo_max_lead_rad: DEFAULT_SERVO_MAX_LEAD_RAD,
            kinematics: Some(KinematicsModel::RebotDevArm),
            workspace: Some(WorkspacePolicy::rebot_dm()),
            camera_mount: CameraMount::default(),
            gripper_policy: Some(GripperPolicy::rebot_dm()),
            #[cfg(not(target_arch = "wasm32"))] grasp: Some(crate::grasp::GraspSetup::default()),
            #[cfg(not(target_arch = "wasm32"))] vision_detectors: None,
            gravity_comp: Some(GravityCompPolicy::rebot_dm()),
            joint_tracking: Some(JointTrackingConfig::rebot_dm()),
            damiao_ranges: Some(vec![
                DamiaoRange::REBOT_DM_J1_J3, DamiaoRange::REBOT_DM_J1_J3, DamiaoRange::REBOT_DM_J1_J3,
                DamiaoRange::REBOT_DM_J4_J7, DamiaoRange::REBOT_DM_J4_J7, DamiaoRange::REBOT_DM_J4_J7,
                DamiaoRange::REBOT_DM_J4_J7,
            ]),
            damiao_gripper: Some(DamiaoGripperDrive::rebot_dm()),
            expected_timeout_counts: Some(vec![
                Some(2000), Some(2000), Some(2000), Some(2000), Some(2000), Some(2000), Some(0),
            ]),
            control_mode: None,
            tx_budget_ms: Some(10),
            tx_stall_ticks: None,
            tx_frame_max_age_ms: None,
            speed_cap: None,
            jog_speed_scale_max: None,
            jog_lag: None,
            jog: Some(crate::jog::JogProfileConfig::default()),
            servo_identification: Some(Box::new(ServoIdentificationProfile::b601_dm())),
            // J1 backlash 0.28-0.30 deg (camera, real arm 2026-11-18): every saved-pose move and the
            // final grasp / place descent end from the same side (src/backlash.rs)
            backlash_approach: Some(crate::backlash::BacklashApproach::default()),
            // J1/J2 free-motion residuals from 1,631 real B601-DM moving samples:
            // p99/max = 1.63/2.00 and 3.23/3.81 N·m. J3..J6 use the 2026-11-21 values.
            // Contact detection is uncalibrated and off by default.
            collision: Some(crate::collision::CollisionPolicy {
                enabled: false,
                thresholds_nm: [3.0, 4.0, 3.9, 1.43, 0.87, 0.45],
                // J2..J4 show support residuals at the folded pose (real arm, 2026-11-12).
                rest_exempt_joints: Some([false, true, true, true, false, false]),
                rest_tolerances: Some([0.5, 0.08, 0.08, 0.5, 0.5, 0.5]),
                ..Default::default()
            }),
            // 60 % of TMAX for 100 ms on J1-J6: 16.8 N·m on J1-J3, 6.0 N·m on J4-J6. Chosen
            // 2026-11-12 after the J4 stall incident for the Mean Well LRS-150-24 in use
            // (24 V 6.5 A, overload hiccup measured at ~8.5 A); 0.85 is the value intended
            // with the recommended LRS-350-24 (14.6 A).
            torque_guard: Some(crate::torque_guard::TorqueGuardPolicy { ratio: 0.60, ..Default::default() }),
            // Mean Well LRS-150-24 in use: 6.5 A rated, overload hiccup measured at ~8.5 A in a
            // teardown. For the recommended LRS-350-24 set supply_rated_a 14.6 and
            // supply_trip_a ~18 (its datasheet overload range is 110-140 % of rated; not
            // measured). Motor parameters are datasheet values (src/power.rs).
            power_budget: Some(crate::power::PowerBudget::rebot_dm()),
            hardware: None,
            urdf: None,
            urdf_sha256: None,
            chain: None,
            model_offsets_rad: Some(crate::kinematics::B601DM_MODEL_OFFSETS_RAD.to_vec()),
            gripper_joint: None,
            #[cfg(not(target_arch = "wasm32"))] feetech: None,
            #[cfg(not(target_arch = "wasm32"))] robstride: None,
            #[cfg(not(target_arch = "wasm32"))] fashionstar: None,
            zero_pose: Some(ZeroPoseDoc::rebot_b601()),
            zero_reference: Some(zero_reference),
            calibration_tool: Some(CalibrationToolSpec::b601dm_gripper()),
            active_tool: crate::tool::ActiveToolInfo::default(),
            tcp_offset: [0.0; 3],
            base_check_points_end_m: Vec::new(),
            permanent_tool_check_points_end_m: Vec::new(),
            transient_payload_check_points_end_m: Vec::new(),
            physical_contact_end_m: None,
            contact_opening_m: None,
            dynamics_qualified: true,
            torque_shadow_enabled: true,
            cell: None,
            cell_host: None,
            ui: Some(arm_ui::b601_dm_decl()),
            arm_model: crate::chain::ArmModel::REBOT_DEV_ARM,
            #[cfg(not(target_arch = "wasm32"))]
            jog_bulk_digest: None,
        }
    }
}
