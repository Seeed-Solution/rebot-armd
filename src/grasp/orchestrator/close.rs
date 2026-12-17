use super::*;

impl Orchestrator {
    pub(super) async fn close_and_lift(&self, planned: &PlannedGrasp) -> Result<(bool, Option<f32>), Stop> {
        self.close_and_lift_with_policy(planned, false).await
    }

    pub(super) async fn close_and_lift_with_policy(
        &self,
        planned: &PlannedGrasp,
        requires_lift_settled: bool,
    ) -> Result<(bool, Option<f32>), Stop> {
        let s = &self.setup;
        let closed = self.gripper_phase_with_torque("close", 0.8, GripperCommand::Close, planned.request.close_torque_nm).await?;
        if let Some(w) = self.held_width_m().await {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeldWidth { held_width_m: w });
            self.update_action_if_legacy(|a| a.held_width_m = Some(w)).await;
        }
        let holding = closed.holding == Some(true);
        let lift_to = |p: Vec3| GoalSpec::Absolute { p: [p[0], p[1], s.table_z_m + s.lift_height_m], r: None };
        if !holding {
            self.gripper_phase("release", 0.85, GripperCommand::Open).await?;
        }
        self.phase("lift", 0.9).await?;
        let p = self.tcp_pose().await.p;
        let _lift = self.move_arm_in(GoalFrame::Tcp, "lift", lift_to(p), s.descend_speed_mps).await?;
        #[cfg(feature = "ibvs-mask")]
        if requires_lift_settled {
            ibvs_mask::require_settled("lift", _lift)?;
        }
        #[cfg(not(feature = "ibvs-mask"))]
        let _ = (requires_lift_settled, _lift);
        if !holding {
            return Err(fail("NOT_HOLDING", format!("Jaws closed without holding the object (gap {:.2} rad)", closed.gripper_gap_rad.unwrap_or(0.0))));
        }
        let r_lift = self.pose().await.r;
        let tool_z = kinematics::column(&r_lift, 2)[2];
        let tilt = (-tool_z).clamp(-1.0, 1.0).acos().to_degrees();
        tracing::info!("Grasp {}: lift tilt {:.2}°", self.id, tilt);
        // the object may slip out while lifting. Under position control the jaw settles on its
        // hold target and the grip torque fades when the object only shifted or turned in the
        // jaws, so a failed torque rule is decided by a re-grip: a close with grasp detection
        // stops on the object (holding) or runs to closed (dropped)
        let (held, gap) = self.holding_now().await?;
        if held {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                kind: crate::rt_core::action_diag::PostLiftKind::Held,
                gripper_gap_rad: None,
            });
            self.update_action_if_legacy(|a| a.post_lift = Some("held".into())).await;
            return Ok((true, closed.gripper_gap_rad));
        }
        tracing::info!("Grasp {}: grip torque gone after the lift (gap {gap:.2} rad), re-gripping", self.id);
        let regrip = self.gripper_phase_with_torque("regrip", 0.95, GripperCommand::Close, planned.request.close_torque_nm).await?;
        let gap = regrip.gripper_gap_rad.unwrap_or(gap);
        if regrip.holding == Some(true) {
            if let Some(w) = self.held_width_m().await {
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeldWidth { held_width_m: w });
                self.update_action_if_legacy(|a| a.held_width_m = Some(w)).await;
            }
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                kind: crate::rt_core::action_diag::PostLiftKind::Regripped,
                gripper_gap_rad: None,
            });
            self.update_action_if_legacy(|a| a.post_lift = Some("regripped".into())).await;
            return Ok((true, Some(gap)));
        }
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
            kind: crate::rt_core::action_diag::PostLiftKind::Dropped,
            gripper_gap_rad: Some(gap),
        });
        self.update_action_if_legacy(|a| { a.post_lift = Some("dropped".into()); a.gripper_gap_rad = Some(gap); }).await;
        Err(fail("DROPPED", format!("Object no longer held after the lift: the re-grip closed to {gap:.2} rad from closed")))
    }
}
