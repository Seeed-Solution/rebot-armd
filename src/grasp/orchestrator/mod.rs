mod adaptive;
pub mod gate;
mod multiview;
mod probes;
mod tilt;
mod tracking;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::estimate::{EstimateChain, SourceResult};
use crate::kinematics::{self, Vec3};
use crate::macro_action::{fail, ContactGuard, MacroCtx, Stop, SubDone};
use crate::model::HoldingMode;
use crate::motion::{self, GoalFrame, GoalSpec, GripperCommand, MotionError, RelFrame, Speed};
use crate::supervisor::ArmSupervisor;
use super::{
    approach_pose, box_centre, camera_down_pose, envelope_with_contact, grasp_mode, grasp_plane,
    median, table_violation, transition_pose, CamModel, DepthCache,
    DetectionFrame, DetectionSource, GraspSetup, HeightSource, PlannedGrasp,
    PreOpen, Tracker, VisionMode, WidthSource, YawSource, TABLE_CLEARANCE_M,
};

pub use gate::{
    evaluate_gate, jaw_cut, unverified_no_lens_centre, HeightSpan, JawGatePass, View,
};
pub use probes::{
    align_guard, border_free_aim, clipped_at_ends, frames_angle, frames_angle_by, frames_width_px,
    parallax_distance, roll_about_tool_across_long_side, roll_across_long_side, scale_height,
    scale_height_bounds, top_face_u,
    touches_border, yaw_chain, Centred, Lateral, ScaleHeightOutcome, YawOutcome, BORDER_SHIFTS,
    HEIGHT_PROBE_TOL_M, LATERAL_MIN_SHIFT_PX, PROBE_FALLBACK_DZ_M,
};

// ---- orchestrator ----

const POLL: Duration = crate::macro_action::POLL;

/// Grasp phases on top of the shared macro-action primitives ([`MacroCtx`], via `Deref`).
pub struct Orchestrator {
    pub ctx: MacroCtx,
    pub close_torque_nm: Option<f32>,
    pub source: Arc<dyn DetectionSource>,
    pub setup: GraspSetup,
    pub cam: CamModel,
    /// Points kept above the table on every sub-motion ([`crate::grasp::envelope`]).
    pub envelope: Vec<Vec3>,
    /// Active tool TCP offset in `end_link` frame (m).
    pub tcp_offset: [f64; 3],
    /// Each centring step triggers its own frame (perception API 2) instead of reading the
    /// continuous results.
    pub triggered: bool,
    /// `camera_mount.offset_m` is set: the lens position (height probe) is known.
    pub lens_known: bool,
    /// Perception API depth pipeline is available.
    pub depth_available: bool,
    /// The provider's model generation at the start: a frame from another one fails the grasp.
    pub generation: Option<u64>,
    /// Provider instance pinned with the mode reading at admission.
    pub instance_id: Option<String>,
    /// Latest inference timing reported by the active grasp's triggered detector.
    pub last_inference_time_ms: Mutex<Option<f64>>,
    /// Tracking frames that matched the target under another label ([`Self::record_label_flip`]).
    pub label_flips: std::sync::atomic::AtomicU32,
}

/// A guarded grasp insertion ([`Orchestrator::insert`]): the TCP goal, the linear speed and
/// the same-side approach request of its final segment.
#[derive(Debug, Clone, Copy)]
struct Insertion {
    goal_tcp: Vec3,
    speed_mps: f64,
    approach: Option<crate::backlash::Request>,
}

impl std::ops::Deref for Orchestrator {
    type Target = MacroCtx;
    fn deref(&self) -> &MacroCtx { &self.ctx }
}

impl Orchestrator {
    /// Applies a diagnostic `ActionStatus` update on Legacy owner, or emits a stream patch via
    /// `rt_core::stream` on `OWNER_EXECUTOR` (0 `SupervisorLock`, 0 RT allocation).
    async fn update_action_if_legacy(&self, f: impl FnOnce(&mut crate::motion::ActionStatus)) {
        if !self.is_executor() {
            self.sup.inner().write().await.update_action(self.id, f);
        }
    }

    fn emit_diag(&self, kind: crate::rt_core::action_diag::ActionDiagKind) {
        if self.is_executor() {
            let _ = self.sup.hub().push_action_diag(
                crate::rt_core::action_diag::ActionDiagPatch {
                    action_id: self.id,
                    kind,
                },
            );
        }
    }

    fn emit_estimates(
        &self,
        list: crate::rt_core::action_diag::EstimateListKind,
        entries: &[crate::motion::EstimateEntry],
    ) {
        if self.is_executor() {
            self.sup
                .hub()
                .push_action_estimates(self.id, list, entries);
        }
    }

    async fn arm_dof(&self) -> usize {
        if self.is_executor() {
            self.sup
                .hub()
                .prep_env()
                .map_or(6, |e| e.config.arm_model.arm_dof())
        } else {
            self.sup.inner().read().await.config.arm_model.arm_dof()
        }
    }

    pub(super) async fn gripper_policy(&self) -> Option<crate::model::GripperPolicy> {
        if self.is_executor() {
            self.sup
                .hub()
                .prep_env()
                .and_then(|e| e.config.gripper_policy.clone())
        } else {
            self.sup.inner().read().await.config.gripper_policy.clone()
        }
    }

    pub(super) async fn held_width_m(&self) -> Option<f32> {
        if self.is_executor() {
            let env = self.sup.hub().prep_env()?;
            let snap = self.sup.hub().latest()?;
            let require_real = env.requires_real_jaw_curve;
            let p = env.config.gripper_policy.as_ref()?;
            if require_real && p.jaw_opening.is_none() {
                return None;
            }
            let idx = env.config.gripper_index().unwrap_or(6);
            let m = snap.rt.positions.get(idx).copied().unwrap_or(0.0);
            Some(p.opening_m(m))
        } else {
            let inner = self.sup.inner().read().await;
            let require_real = inner.requires_real_jaw_curve();
            inner.config.gripper_policy.as_ref().and_then(|p| {
                if require_real && p.jaw_opening.is_none() {
                    return None;
                }
                let idx = inner.config.gripper_index().unwrap_or(6);
                let m = inner.measured_positions.get(idx).copied().unwrap_or(0.0);
                Some(p.opening_m(m))
            })
        }
    }

    /// Every grasp sub-motion in `EndLink` frame: WORKSPACE_VIOLATION before anything is
    /// installed when its straight path takes the envelope below table clearance.
    async fn move_arm(&self, phase: &str, spec: GoalSpec, linear: f64) -> Result<SubDone, Stop> {
        self.move_arm_in(GoalFrame::EndLink, phase, spec, linear).await
    }

    pub(super) async fn move_arm_in(&self, frame: GoalFrame, phase: &str, spec: GoalSpec, linear: f64) -> Result<SubDone, Stop> {
        self.move_arm_final_in(frame, phase, spec, linear, None).await
    }

    /// [`move_arm_in`](Self::move_arm_in) with an optional same-side final approach.
    async fn move_arm_final_in(&self, frame: GoalFrame, phase: &str, spec: GoalSpec, linear: f64, approach: Option<crate::macro_action::FinalApproach>) -> Result<SubDone, Stop> {
        self.move_arm_final_in_guarded(frame, phase, spec, linear, approach, None)
            .await
            .map(|(done, _)| done)
    }

    /// [`move_arm_final_in`](Self::move_arm_final_in) folding an optional [`ContactGuard`]
    /// atomically into `ChildSpec.contact` at `InstallChild` time (0 lock pre-check on Executor).
    pub(super) async fn move_arm_final_in_guarded(
        &self,
        frame: GoalFrame,
        phase: &str,
        spec: GoalSpec,
        linear: f64,
        approach: Option<crate::macro_action::FinalApproach>,
        contact: Option<ContactGuard>,
    ) -> Result<(SubDone, crate::macro_action::ContactWatch), Stop> {
        if !self.alive().await {
            return Err(Stop::Cancelled);
        }
        let snap = self.ctx.snapshot(self.deadline).await?;
        let input = snap.plan_input_in(frame).map_err(crate::macro_action::arm_fail)?;
        let spec = if input.arm.arm_dof() == 5 {
            match spec {
                GoalSpec::Absolute { p, r } => GoalSpec::AbsoluteEx { p, r, auto_yaw: true },
                other => other,
            }
        } else {
            spec
        };
        let (goal, _yaw_free) = motion::resolve_goal_ex(&input, &spec);
        let goal_end = motion::goal_to_end(&goal, &input);
        if let Some(e) = table_violation(&input.arm.fk(&input.q0), &goal_end, &self.envelope, self.setup.table_z_m) {
            if let MotionError::WorkspaceViolation { ref detail, .. } = e {
                if self.is_executor() {
                    self.sup
                        .hub()
                        .push_action_workspace_violation(self.id, (**detail).clone());
                } else {
                    self.sup.inner().write().await.set_action_workspace_violation(self.id, (**detail).clone());
                }
            }
            return Err(crate::macro_action::arm_fail(e.into()));
        }
        self.ctx.move_arm_staged_in_with_table_guarded(
            frame,
            phase,
            spec,
            Speed { linear, angular: motion::DEFAULT_ANGULAR_RPS },
            approach,
            Some((self.envelope.clone(), self.setup.table_z_m + TABLE_CLEARANCE_M)),
            contact,
        ).await.map_err(|(stop, _)| stop)
    }

    /// The frame ran with the model set the grasp started with (or either side does not report it).
    fn same_models(&self, frame: &DetectionFrame) -> bool {
        !matches!((self.generation, frame.model_generation), (Some(a), Some(b)) if a != b)
    }

    /// Read one fresh exposure from either a streaming or triggered provider.
    pub(super) async fn next_frame(
        &self,
        after: &mut Option<u64>,
        focus: &super::MaskFocus,
        not_before: Instant,
    ) -> Result<DetectionFrame, Stop> {
        let until = self.deadline.min(not_before.max(Instant::now())
            + Duration::from_secs_f64(self.setup.lost_timeout_s.max(3.0)));
        let read = async {
            tokio::time::sleep_until(not_before.into()).await;
            loop {
                self.check().await?;
                let frame = if self.triggered {
                    self.trigger_tracking_frame(*after, focus, not_before, until, false).await
                } else {
                    self.source.next_frame_strict(*after, 200).await
                }.map_err(|e| fail("DETECTION_UNAVAILABLE", e))?;
                if let Some(frame) = frame {
                    if !self.same_models(&frame) || matches!((&self.instance_id, &frame.instance_id), (Some(a), Some(b)) if a != b) {
                        return Err(fail("DETECTION_UNAVAILABLE", "vision provider or model changed during grasp"));
                    }
                    if after.is_none_or(|id| frame.frame_id > id) {
                        *after = Some(frame.frame_id);
                        let fresh = frame.policy_captured_at.is_none_or(|at| at >= not_before);
                        if fresh && frame.captured_at >= not_before {
                            return Ok(frame);
                        }
                    }
                }
                tokio::time::sleep(POLL).await;
            }
        };
        tokio::select! {
            result = read => result,
            _ = tokio::time::sleep_until(until.into()) => {
                self.check().await?;
                Err(fail("TARGET_LOST", self.no_frame_message("No fresh detection frame")))
            }
            stop = async { loop { tokio::time::sleep(POLL).await; self.check().await?; } } => stop,
        }
    }

    pub(super) async fn set_mask_focus(&self, label: Option<String>, box_norm: [f64; 4], ttl_ms: u64) {
        if let Err(e) = self.source.set_mask_focus(label, box_norm, ttl_ms).await {
            tracing::debug!("Mask focus request failed (ignored): {e}");
        }
    }

    fn live_hard_error_m(
        &self,
        planned: &PlannedGrasp,
        view_pose: &crate::kinematics::Pose,
        tcp_xy: [f64; 2],
        ref_z: f64,
    ) -> f64 {
        if let Some(e) = planned.jaw.as_ref().map(|j| j.hard_error_m()).filter(|e| e.is_finite()) {
            return e;
        }
        let cam_o = self.cam.origin(view_pose);
        let dist = kinematics::norm(&kinematics::sub(&cam_o, &[tcp_xy[0], tcp_xy[1], ref_z]));
        let scale_e = crate::grasp_select::snapshot::SCALE_ERROR * tcp_xy[0].hypot(tcp_xy[1]);
        let he_e = crate::grasp_select::snapshot::HAND_EYE_ERROR_DEG.to_radians().tan() * dist;
        let contour_e = crate::grasp_select::snapshot::CONTOUR_ERROR_PX * dist / self.cam.fx.min(self.cam.fy);
        scale_e.max(he_e) + contour_e
    }

    /// Convert a completed gripper sub-motion's reported `gripper_gap_rad` back to the achieved
    /// jaw opening (m) using the stored `GripperPolicy` opening calibration curve.
    pub(super) fn achieved_opening_m(
        policy: &crate::model::GripperPolicy,
        done: SubDone,
    ) -> Option<f64> {
        let gap = done.gripper_gap_rad?;
        if !gap.is_finite() {
            return None;
        }
        let dir = if policy.closed_rad >= policy.open_rad { 1.0_f32 } else { -1.0_f32 };
        let measured_j7 = policy.closed_rad - gap * dir;
        let w = f64::from(policy.opening_m(measured_j7));
        w.is_finite().then_some(w)
    }

    /// Effective jaw opening (m) after a J7 open or pre-open move completes:
    /// - When `policy` is calibrated: `min(commanded_m, achieved_m)` from `done.gripper_gap_rad`
    ///   (fails closed with `NO_WIDTH_EVIDENCE` if measured J7 position is missing/non-finite).
    /// - When `policy` is uncalibrated (or absent): keeps `commanded_m` and returns `true` for
    ///   `uncalibrated` so callers label `unverified:gripper_uncalibrated` in tracing.
    pub(super) fn effective_opening_m(
        policy: Option<&crate::model::GripperPolicy>,
        commanded_m: f64,
        done: SubDone,
    ) -> Result<(f64, bool), Stop> {
        let Some(p) = policy else {
            return Ok((commanded_m, true));
        };
        if !p.is_calibrated() {
            return Ok((commanded_m, true));
        }
        let Some(achieved_m) = Self::achieved_opening_m(p, done) else {
            return Err(fail(
                "NO_WIDTH_EVIDENCE",
                "calibrated gripper move completed without a finite measured jaw position",
            ));
        };
        Ok((commanded_m.min(achieved_m), false))
    }

    #[allow(clippy::too_many_arguments)]
    async fn run_live_jaw_gate(
        &self,
        planned: &PlannedGrasp,
        views: &[View],
        span: HeightSpan,
        open_width_m: f64,
        gripper_uncalibrated: bool,
        max_w_cap: Option<f64>,
        stage: &'static str,
        contact: Option<Vec3>,
        scan_fallback: Option<&View>,
    ) -> Result<JawGatePass, Stop> {
        if !self.lens_known {
            if planned.tool_tilt_deg > 0.0 {
                return Err(fail("NO_WIDTH_EVIDENCE", "tilted insertion requires a calibrated lens centre"));
            }
            let pass = unverified_no_lens_centre(self.lens_known)?;
            tracing::warn!(
                "Grasp {}: live jaw gate ({stage}) unverified:no_lens_centre — calibrate camera_mount.offset_m to enable live jaw width verification",
                self.id
            );
            return Ok(pass);
        }
        if gripper_uncalibrated {
            tracing::warn!(
                "Grasp {}: live jaw gate ({stage}) unverified:gripper_uncalibrated — calibrate gripper_policy.jaw_opening to verify achieved jaw opening (using commanded {:.4} m)",
                self.id,
                open_width_m,
            );
        }
        let tcp_now = self.tcp_pose().await;
        let u3 = kinematics::column(&tcp_now.r, 1);
        let jaw = if contact.is_some() { u3 } else { [u3[0], u3[1], 0.0] };
        let p = contact.unwrap_or(tcp_now.p);
        let xy = [p[0], p[1]];
        let view_pose = views.first().map(|v| v.pose).unwrap_or(tcp_now);
        let hard_error_m = self.live_hard_error_m(planned, &view_pose, xy, span.lo_z);
        // Tilted jaws project the occupied slab, including material below the estimated top.
        let span = if contact.is_some() {
            HeightSpan { lo_z: span.lo_z.min(self.setup.table_z_m), ..span }
        } else {
            span
        };
        let mv_footprint = planned.multiview.as_ref().map(|mv| mv.footprint_poly.as_slice());
        let pass = gate::evaluate_gate_3d_with_clip(
            &self.cam,
            views,
            scan_fallback,
            span,
            p,
            jaw,
            hard_error_m,
            open_width_m,
            max_w_cap,
            mv_footprint,
        )?;
        if let Some(fit) = pass.fit() {
            let evidence = if gripper_uncalibrated {
                crate::grasp_select::admission::UNVERIFIED_GRIPPER_UNCALIBRATED
            } else {
                fit.evidence
            };
            tracing::info!(
                "Grasp {}: live jaw gate ({stage}) PASS span={} [{:.3}, {:.3}] m views={} width_source={} evidence={} cut=[{:.4}, {:.4}] m reserve={:.4} m min_open={:.4} m open={:.4} m",
                self.id,
                pass.span_source(),
                span.lo_z,
                span.hi_z,
                pass.views_used(),
                pass.width_source(),
                evidence,
                fit.lo_m,
                fit.hi_m,
                fit.reserve_m,
                fit.min_opening_m,
                open_width_m,
            );
        }
        if pass.is_verified() {
            self.report_width_source(pass.width_source()).await;
        }
        Ok(pass)
    }

    /// Publishes the evidence that decided the live jaw gate (`ActionStatus::width_source`).
    async fn report_width_source(&self, source: &'static str) {
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::WidthSource {
            source: crate::rt_core::action_diag::ShortLabel::new_truncated(source),
        });
        self.update_action_if_legacy(|a| a.width_source = Some(source.into())).await;
    }

    /// Run the selected backend after the shared evidence check.
    async fn run_selected(&self, planned: &PlannedGrasp) -> Result<(bool, Option<f32>), Stop> {
        self.report_multiview_evidence(planned).await;
        if let Some(gate) = planned
            .fresh_target_gate
            .as_ref()
            .filter(|_| !planned.fresh_target_verified)
        {
            let mut mode = None;
            crate::grasp::multiview::verify_fresh_target(self.source.as_ref(), gate, &mut mode)
                .await
                .map_err(crate::macro_action::arm_fail)?;
        }
        if let super::Planner::Plugin(name) = planned.request.planner {
            let plugin = super::plugin::StrategyRegistry::global().get(name)
                .ok_or_else(|| fail("UNSUPPORTED", format!("grasp plugin {name:?} is not registered")))?;
            return plugin.execute(self, planned).await;
        }
        if let Some(pa) = planned.adaptive.as_ref() {
            self.report_tool_tilt(planned.tool_tilt_deg).await;
            self.run_adaptive(planned, pa).await
        } else {
            self.run(planned).await
        }
    }

    async fn run(&self, planned: &PlannedGrasp) -> Result<(bool, Option<f32>), Stop> {
        let s = &self.setup;
        let open_done = self.gripper_phase("open", 0.02, GripperCommand::Open).await?;

        // coarse approach: tool axis down, or (camera-down) optical axis down with the camera
        // centre above the estimate
        let camera_down = planned.camera_down;
        let tilt_deg = planned.tool_tilt_deg;
        if tilt_deg == 0.0 {
            self.report_tool_tilt(0.0).await;
        }
        let pose0 = self.pose().await;
        let tcp0 = self.tcp_pose().await;
        // depth capture runs when depth is a height source or recorded (`height_record`), or
        // decides the yaw (`yaw_sources`); the depth yaw / width record and the depth width
        // source use it when it ran
        let depth = self.triggered && self.depth_available && self.lens_known
            && (s.height_sources.contains(&HeightSource::Depth) || s.height_record.contains(&HeightSource::Depth)
                || s.yaw_sources.contains(&YawSource::Depth));
        let (depth_cache, start_frame_id) = if depth {
            self.depth_start_frame(planned, &pose0).await
        } else {
            (DepthCache::default(), None)
        };

        self.phase("approach", 0.1).await?;
        let target = planned.target;
        let is_5dof = self.arm_dof().await == 5;
        let r_ref_p = if camera_down { &pose0.p } else { &tcp0.p };
        let r_ref = if is_5dof { motion::apply_auto_yaw(r_ref_p, &target, pose0.r) } else { pose0.r };
        let goal = if camera_down { camera_down_pose(&r_ref, &target, s, &self.cam, &self.envelope) } else { approach_pose(&r_ref, &target, s) };
        if camera_down {
            let height = goal.p[2] - s.table_z_m;
            if height > s.approach_height_m + 1e-6 {
                tracing::info!("Grasp {}: camera-down acquisition at {height:.3} m (approach_height_m {:.3}) for table clearance", self.id, s.approach_height_m);
                if self.is_executor() {
                    self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::AcquireHeight {
                        height_m: height as f32,
                    });
                } else {
                    self.sup.inner().write().await.set_action_acquire_height(self.id, height as f32);
                }
            }
        }
        let approach_frame = if camera_down { GoalFrame::EndLink } else { GoalFrame::Tcp };
        let done = self.move_arm_in(approach_frame, "approach", GoalSpec::Absolute { p: goal.p, r: Some(goal.r) }, s.approach_speed_mps).await?;

        // closed-loop centring onto the grip pixel, or (camera-down) the image centre
        self.phase("centring", 0.3).await?;
        self.set_mask_focus(Some(planned.request.label.clone()), planned.request.box_norm, 2000).await;
        let grip_px = self.cam.to_px(s.grip_pixel_norm);
        let (aim_px, aim_name) = if camera_down { ([self.cam.cx, self.cam.cy], "the image centre") } else { (grip_px, "the grip point") };
        let plane = match planned.multiview.as_ref() {
            Some(mv) => s.table_z_m + s.grasp_height_m.max(mv.height_above_table_m()),
            None => grasp_plane(s),
        };
        let pose = self.pose().await;
        let predicted_pt = if planned.multiview.is_some() {
            [target[0], target[1], plane]
        } else {
            target
        };
        let predicted = self.cam.project(&pose, &predicted_pt).map(|p| self.cam.to_norm(p)).unwrap_or(s.grip_pixel_norm);
        let mut tracker = Tracker { label: planned.request.label.clone(), predicted: planned.request.box_norm, gate_px: s.acquire_dist_px };
        // the request box was seen from `pose0`: its size scales with the target's optical depth
        let depth_at = |p: &kinematics::Pose| kinematics::dot(&kinematics::column(&self.cam.rotation(p), 2), &kinematics::sub(&target, &self.cam.origin(p)));
        tracker.predict_at_scaled(predicted, depth_at(&pose0) / depth_at(&pose));
        let mut after = start_frame_id;
        let (mut c, mut c_since) = self.centre("centring", 0.3, &mut tracker, aim_px, aim_name, plane, done.at, &mut after, s.max_iterations, true).await?;
        // a box cut by the image border at the aim (look-down v5: the point under the jaws is
        // near the bottom edge) has its centre off the target's: centre the box uncut at an aim
        // inside the image; the later steps use those frames, and the `shift` phase moves the
        // target onto the aim
        let mut centred_at = aim_px;
        for attempt in 0..BORDER_SHIFTS {
            let Some(inner) = border_free_aim(&c.frames, centred_at, self.cam.size, s.centre_tol_px + 4.0, attempt) else { break };
            tracing::info!("Grasp {}: box cut by the image border at {aim_name}, centring at ({:.0}, {:.0}) px", self.id, inner[0], inner[1]);
            (c, c_since) = self.centre("centring", 0.3, &mut tracker, inner, "the border-free aim", plane, Instant::now(), &mut after, s.max_iterations, true).await?;
            centred_at = inner;
        }
        let shifted = centred_at != aim_px;
        let cut = c.frames.iter().any(|d| touches_border(&d.box_norm, self.cam.size));
        if shifted || cut {
            let shift_px = shifted.then(|| [(centred_at[0] - aim_px[0]) as f32, (centred_at[1] - aim_px[1]) as f32]);
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::Border {
                kind: if cut {
                    crate::rt_core::action_diag::BorderKind::Cut
                } else {
                    crate::rt_core::action_diag::BorderKind::Shifted
                },
                shift_px,
            });
            self.update_action_if_legacy(|a| {
                a.border = Some(if cut { "cut" } else { "shifted" }.into());
                a.border_shift_px = shift_px;
            }).await;
        }
        let last = c.last.clone();

        // the overhead depth trigger replaces `after` and `c.last` / `c.frames` with its frame
        // only when it is strictly newer (`frame_id > *after`) and captured after settle
        let (depth_meas, depth_fresh_width_m, depth_why) = if depth {
            match self.depth_overhead(&planned.request.label, &mut c, c_since, &mut after, &pose0, depth_cache).await {
                Ok((m, fresh_w)) => (Some(m), fresh_w, "no_measurement"),
                Err(why) => (None, None, why),
            }
        } else {
            (None, None, "unavailable")
        };
        let depth_res = depth_meas.as_ref().ok_or(depth_why);

        // object height: record-only sources first (they do not move the arm), then the
        // `height_sources` in order until one accepts; `grasp_height_m` when none does. Box
        // centres map onto the object's top plane, the jaws close part way up the object
        let label = &planned.request.label;
        let record: Vec<HeightSource> = s.height_record.iter().copied().filter(|x| !s.height_sources.contains(x)).collect();
        let mut chain = EstimateChain::new();
        for src in &record {
            let (name, value, r) = if *src == HeightSource::Depth { self.depth_source(depth, depth_res) } else { self.prior_source(label) };
            chain.offer(&name, value, r, true);
        }
        self.write_estimates(&chain).await;
        let mut reasons: Vec<String> = Vec::new();
        let mut probe_evidence = probes::ProbeEvidence::default();
        if let Some(mv) = planned.multiview.as_ref() {
            let h = mv.height_above_table_m();
            chain.offer("multiview", Some(h), SourceResult::Accept(h), false);
            self.write_estimates(&chain).await;
        }
        for src in &s.height_sources {
            if chain.done() { break; }
            // a prior does not override a measured too-tall result
            if *src == HeightSource::Prior && chain.vetoed() { continue; }
            let (name, value, r) = match src {
                HeightSource::Depth => self.depth_source(depth, depth_res),
                HeightSource::Prior => self.prior_source(label),
                // only a too-tall measurement is a result; stop / fault / other failures end the grasp
                HeightSource::Probe => match self.probe_height(&c, label, &mut after).await {
                    Ok((Ok((h, source)), ev)) => { probe_evidence = ev; (source.to_string(), None, SourceResult::Accept(h)) }
                    Ok((Err(reason), ev)) => { probe_evidence = ev; ("probe".to_string(), None, SourceResult::Reject(reason)) }
                    Err(Stop::Fail(code, msg)) if code == "OBJECT_TOO_TALL" => ("probe".to_string(), None, SourceResult::Veto(Stop::Fail(code, msg))),
                    Err(stop) => return Err(stop),
                },
            };
            // `height_reason` keeps the reasons of the non-depth sources (depth's are in `height_estimates`)
            if let (SourceResult::Reject(reason), false) = (&r, *src == HeightSource::Depth) { reasons.push(reason.clone()); }
            chain.offer(&name, value, r, false);
            self.write_estimates(&chain).await;
        }
        let chosen = match chain.finish() { Ok((chosen, _)) => chosen, Err((stop, _)) => return Err(stop) };

        let mut close_h = s.grasp_height_m;
        let mut plane = plane;
        let depth_chosen = chosen.as_ref().is_some_and(|(_, source)| source.starts_with("depth"));
        match &chosen {
            Some((h, source)) => {
                plane = s.table_z_m + s.grasp_height_m.max(*h);
                close_h = (*h * s.height_grasp_fraction).clamp(s.grasp_height_m, s.max_grasp_height_m);
                tracing::info!("Grasp {}: object top {h:.3} m above the table ({source}), closing at {close_h:.3} m", self.id);
                let src_label = if depth_chosen { "depth".to_string() } else { source.clone() };
                if self.is_executor() {
                    self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeightDecision {
                        source: crate::rt_core::action_diag::ShortLabel::new_truncated(&src_label),
                        object_height_m: Some(*h as f32),
                        reason: None,
                    });
                } else {
                    self.update_action_if_legacy(|a| {
                        a.height_source = Some(src_label);
                        a.object_height_m = Some(*h as f32);
                    }).await;
                }
            }
            None => {
                let joined = (!reasons.is_empty()).then(|| reasons.join(","));
                if self.is_executor() {
                    let reason = joined
                        .as_deref()
                        .map(|r| self.sup.hub().intern_action_diag_str(self.id, r));
                    self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeightDecision {
                        source: crate::rt_core::action_diag::ShortLabel::new_truncated("setup"),
                        object_height_m: None,
                        reason,
                    });
                } else {
                    self.update_action_if_legacy(|a| {
                        a.height_source = Some("setup".into());
                        a.height_reason = joined;
                    }).await;
                }
            }
        }
        let height_span = match &chosen {
            Some((_, source)) if source == "multiview" => {
                let mv = planned.multiview.as_ref().expect("multiview chosen");
                HeightSpan::from_multiview(mv.table_base_z_m, mv.height_interval_m)
            }
            Some((h, source)) if source == "prior" => {
                HeightSpan::from_prior(s.table_z_m, *h, s.approach_height_m, close_h)
            }
            Some((h, source)) => {
                let tag = if source.starts_with("depth") {
                    "depth"
                } else if source == "parallax" {
                    "parallax"
                } else {
                    "scale"
                };
                HeightSpan::from_accepted(s.table_z_m, *h, s.approach_height_m, close_h, tag)
            }
            None => match probe_evidence.height_bounds_m {
                Some(bounds_h) => HeightSpan::from_probe_bounds(s.table_z_m, bounds_h, s.approach_height_m, close_h),
                None => HeightSpan::unbounded(s.table_z_m, s.approach_height_m, close_h),
            },
        };
        // depth measurement fields: when depth decided or is record-only (diagnostic)
        if let Some(meas) = depth_meas.as_ref().filter(|_| depth_chosen || record.contains(&HeightSource::Depth)) {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::DepthMeasurement {
                anchor: crate::rt_core::action_diag::ShortLabel::new_truncated(meas.source),
                object_depth_m: meas.depth_m as f32,
                object_length_m: meas.length_m.map(|l| l as f32),
                jaw_clear: meas.jaw_clear,
            });
            self.update_action_if_legacy(|a| {
                a.depth_anchor = Some(meas.source.into());
                a.object_depth_m = Some(meas.depth_m as f32);
                a.object_length_m = meas.length_m.map(|l| l as f32);
                a.jaw_clear = meas.jaw_clear;
            }).await;
        }
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::CloseHeight {
            close_height_m: close_h as f32,
        });
        self.update_action_if_legacy(|a| a.close_height_m = Some(close_h as f32)).await;

        // look-down, centred at a border-free aim: one base move that puts the TCP over the box
        // centre's point on the plane z = `plane`, seen from the centring pose. The point under
        // the TCP on that plane is the grip pixel (the table point under the jaws) moved by the
        // model's parallax between the table and the plane (camera-down: the transition starts
        // from the box centre's ray anyway)
        if shifted && !camera_down {
            self.phase("shift", 0.5).await?;
            let mut xs: Vec<f64> = c.frames.iter().map(|d| self.cam.to_px(box_centre(&d.box_norm))[0]).collect();
            let mut ys: Vec<f64> = c.frames.iter().map(|d| self.cam.to_px(box_centre(&d.box_norm))[1]).collect();
            let centre = [median(&mut xs), median(&mut ys)];
            let tcp_c = motion::end_to_tcp(&c.pose, &self.tcp_offset);
            let under = |z: f64| self.cam.project(&c.pose, &[tcp_c.p[0], tcp_c.p[1], z]);
            let aim = match (under(plane), under(s.table_z_m)) {
                (Some(m), Some(m0)) => [aim_px[0] + m[0] - m0[0], aim_px[1] + m[1] - m0[1]],
                _ => aim_px,
            };
            let (Some(pt), Some(pg)) = (self.cam.plane_point(&c.pose, centre, plane), self.cam.plane_point(&c.pose, aim, plane)) else {
                return Err(fail("CENTRING_FAILED", "Border shift cannot be mapped onto the table plane"));
            };
            let d = [pt[0] - pg[0], pt[1] - pg[1], 0.0];
            self.move_arm_in(GoalFrame::Tcp, "shift", GoalSpec::Relative { frame: RelFrame::Base, d, dyaw: 0.0, dpitch: 0.0, droll: 0.0, level: false, auto_yaw: None }, s.approach_speed_mps).await?;
        }

        // Camera-down transitions use the refreshed ray and the chosen tool orientation.
        let mut tilted_target = None;
        if camera_down {
            self.phase("transition", 0.5).await?;
            // Keep the box-centre 3D point (`t_box`) for `recheck` (comparing pre- vs
            // post-transition box centres), while anchoring TCP XY on the overhead contour
            // midline when multiview is active so curved objects and partial-coverage stereo
            // boxes both centre inside the jaws (Sim (b)).
            let Some((t_box, box_goal)) = transition_pose(&c.pose, self.cam.to_px(box_centre(&last.box_norm)), plane, s, &self.cam) else {
                return Err(fail("CENTRING_FAILED", "The target ray does not meet the table plane"));
            };
            let (t, goal) = match planned.multiview.as_ref() {
                Some(mv) => {
                    let xy = self.multiview_grasp_xy(&c.pose, &last, plane, mv);
                    let t = [xy[0], xy[1], plane];
                    (t, approach_pose(&c.pose.r, &t, s))
                }
                None => (t_box, box_goal),
            };
            let goal = if tilt_deg == 0.0 {
                goal
            } else {
                let contact = [t[0], t[1], s.table_z_m + close_h];
                tilted_target = Some(contact);
                crate::grasp::tilted_pregrasp(goal, contact, tilt_deg)
            };
            let done = self.move_arm_in(GoalFrame::Tcp, "transition", GoalSpec::Absolute { p: goal.p, r: Some(goal.r) }, s.approach_speed_mps).await?;
            if tilted_target.is_some() {
                self.report_tool_tilt(tilt_deg).await;
            }
            // verify the target where the model expects it before descending
            self.recheck(&planned.request.label, &last, &t_box, grip_px, done.at, &mut after, planned.multiview.as_ref()).await?;
        }

        // J6 alignment: close the jaws across the object's short side
        self.phase("align", 0.55).await?;
        let (turn, mut align) = self.choose_alignment(&c, plane, tilted_target.is_some(), planned.multiview.as_ref()).await;

        // grasp width: `width_record` sources first (reported only), then `width_sources` in
        // order until one accepts (reporting and pre-open sizing only; scalars never enter the
        // live jaw gate). Cached start-frame depth never decides width.
        let width_record: Vec<WidthSource> = s.width_record.iter().copied().filter(|x| !s.width_sources.contains(x)).collect();
        let mut wchain = EstimateChain::new();
        let width_of = |src: WidthSource| -> SourceResult {
            let r = match src {
                WidthSource::Mask => self.mask_width_m(&c, plane),
                WidthSource::Depth => match depth_res {
                    Ok(_) => depth_fresh_width_m.ok_or("no_width"),
                    Err(why) => Err(if depth { why } else { "unavailable" }),
                },
            };
            match r { Ok(w) => SourceResult::Accept(w), Err(why) => SourceResult::Reject(why.into()) }
        };
        for src in &width_record {
            wchain.offer(src.name(), None, width_of(*src), true);
        }
        for src in &s.width_sources {
            if wchain.done() { break; }
            wchain.offer(src.name(), None, width_of(*src), false);
        }
        let (chosen_width, width_entries) = match wchain.finish() { Ok(r) => r, Err((_, e)) => (None, e) };
        let measured_width_m = chosen_width.map(|(w, _)| w);
        self.emit_estimates(
            crate::rt_core::action_diag::EstimateListKind::Width,
            &width_entries,
        );
        if let Some(w) = measured_width_m {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::GraspWidth {
                width_m: w as f32,
            });
        }
        self.update_action_if_legacy(|a| {
            a.width_estimates = width_entries;
            if let Some(w) = measured_width_m { a.grasp_width_m = Some(w as f32); }
        }).await;
        // Unknown-lens branch restores exact v1.6.1 scalar-cap TOO_WIDE refusal (mod.rs:567-572).
        if !self.lens_known {
            if let Some(w) = measured_width_m {
                let max_w = self.max_grasp_width().await;
                if max_w > 0.0 && w > max_w {
                    return Err(fail("TOO_WIDE", format!("Object width {w:.3} m exceeds max_grasp_width_m {:.3} m", max_w)));
                }
            }
        }

        if let Some(turn) = turn {
            self.move_arm_in(GoalFrame::Tcp, "align", GoalSpec::Relative { frame: RelFrame::Tool, d: [0.0; 3], dyaw: 0.0, dpitch: 0.0, droll: turn, level: false, auto_yaw: None }, s.approach_speed_mps).await?;
        }

        // Frame-bound live jaw gate over settled TCP and closing axis `u` (before pre-open/descend).
        let policy = self.gripper_policy().await;
        let commanded_full_open_m = policy
            .as_ref()
            .map(|p| f64::from(p.opening_m(p.open_rad)))
            .or_else(|| planned.jaw.as_ref().map(|j| j.open_width_m()))
            .unwrap_or(f64::NAN);
        let (full_open_width_m, gripper_uncalibrated) = if self.lens_known {
            Self::effective_opening_m(policy.as_ref(), commanded_full_open_m, open_done)?
        } else {
            (commanded_full_open_m, policy.as_ref().is_none_or(|p| !p.is_calibrated()))
        };
        let max_w = self.max_grasp_width().await;
        let max_w_cap = (max_w > 0.0).then_some(max_w);
        let mut gate_views = Vec::with_capacity(2);
        // a box cut by the image border (a long object close up) counts through its cross-section
        if let Some(v) = View::from_centred_or_clipped(&c, self.cam.size, "centred") {
            gate_views.push(v);
        }
        // fallback when no acquisition view projects: the request box at the start pose, where
        // the whole object was seen
        let scan_view = self.scan_view(planned, &pose0);
        if let Some(v) = probe_evidence.high_view.take() {
            gate_views.push(v);
        }
        let mut contact = self.check_tilted_contact(tilted_target).await?;
        let mut gate_pass = self
            .run_live_jaw_gate(
                planned,
                &gate_views,
                height_span,
                full_open_width_m,
                gripper_uncalibrated,
                max_w_cap,
                "pre_descend",
                contact,
                scan_view.as_ref(),
            )
            .await?;
        let mut recentered_for_preopen = None;
        // Recenter while upright, then recompute the gate before sizing the tilted opening.
        if !camera_down && tilt_deg > 0.0 {
            let recentred = self.recentre_and_report(&c, plane, close_h, &planned.request.label, &mut after, true).await?;
            self.replace_recentre_view(&mut gate_views, recentred.as_deref())?;
            let (target, tilt_alignment) = self.transition_look_down_tilt(recentred.as_deref().unwrap_or(&c), plane, close_h, tilt_deg, planned.multiview.as_ref()).await?;
            align = tilt_alignment;
            recentered_for_preopen = recentred;
            contact = self.check_tilted_contact(Some(target)).await?;
            gate_pass = self.run_live_jaw_gate(
                planned, &gate_views, height_span, full_open_width_m,
                gripper_uncalibrated, max_w_cap, "tilted_pregrasp", contact, None,
            ).await?;
        }
        let mut active_open_width_m = full_open_width_m;

        // width-based pre-open before descend (floored by live geometric fit.min_opening_m)
        let opening_view = recentered_for_preopen.as_deref().unwrap_or(&c);
        let (pre_open_decision, pre_open_target) = {
            match policy.as_ref() {
                None => (Some("skipped:no_policy".to_string()), None),
                Some(policy) => {
                    let calibrated = policy.is_calibrated();
                    if s.pre_open == PreOpen::Off {
                        (Some("off".to_string()), None)
                    } else if s.pre_open == PreOpen::Auto && !calibrated {
                        (Some("skipped:uncalibrated".to_string()), None)
                    } else if !matches!(align.as_str(), "turned:angle" | "kept:angle" | "turned:multiview" | "kept:multiview")
                        && frames_angle(&opening_view.frames, s.align_min_angle_conf).is_some()
                    {
                        // an elongated mask (confident angle): its narrowest cross-section is the
                        // width across the jaws only once J6 is aligned to it; a round or square
                        // mask (no confident angle) has about the same width in every direction
                        (Some("skipped:not_aligned".to_string()), None)
                    } else if let Err(reason) = align_guard(&opening_view.last, &opening_view.frames, self.cam.size) {
                        (Some(format!("skipped:{reason}")), None)
                    } else if let Some(w) = measured_width_m {
                        let base_target = w + s.pre_open_margin_m;
                        let floor = match gate_pass.fit() {
                            Some(f) => f.min_opening_m,
                            // Unverified no-lens-centre branch keeps the exact 1.6.1 pre-open floor.
                            None => planned.jaw.as_ref().map_or(0.0, |j| {
                                let adm_min = j.fit().map_or(0.0, |f| f.min_opening_m);
                                let scalar_min = if j.hard_error_m().is_finite() {
                                    w + 2.0 * j.hard_error_m() + 2.0 * crate::grasp_select::candidates::MIN_OPENING_RESERVE_M
                                } else {
                                    0.0
                                };
                                adm_min.max(scalar_min)
                            }),
                        };
                        let target_w = if floor.is_finite() && base_target < floor {
                            (floor + 1e-6) as f32
                        } else {
                            base_target as f32
                        };
                        let target_j7 = policy.j7_for(target_w);
                        let full_open_w = policy.opening_m(policy.open_rad);
                        let at_or_beyond_open = target_w >= full_open_w
                            || (target_j7 - policy.open_rad).abs() < 1e-4
                            || if policy.open_rad > policy.closed_rad {
                                target_j7 >= policy.open_rad
                            } else {
                                target_j7 <= policy.open_rad
                            };
                        if at_or_beyond_open {
                            (Some("skipped:open_rad".to_string()), None)
                        } else {
                            let min_j7 = policy.closed_rad.min(policy.open_rad);
                            let max_j7 = policy.closed_rad.max(policy.open_rad);
                            let clamped_j7 = target_j7.clamp(min_j7, max_j7);
                            let span = policy.open_rad - policy.closed_rad;
                            let frac = if span.abs() < 1e-6 { 0.0 } else { ((clamped_j7 - policy.closed_rad) / span).clamp(0.0, 1.0) as f64 };
                            (None, Some((frac, target_w)))
                        }
                    } else {
                        (Some("skipped:no_width".to_string()), None)
                    }
                }
            }
        };

        if let Some((fraction, target_w)) = pre_open_target {
            gate_pass = gate_pass.recheck_opening(f64::from(target_w))?;
            self.phase("preopen", if !camera_down && tilt_deg > 0.0 { 0.72 } else { 0.6 }).await?;
            let pre_done = self.gripper_move("preopen", fraction).await?;
            let (effective_w, pre_uncalibrated) = if self.lens_known {
                Self::effective_opening_m(policy.as_ref(), f64::from(target_w), pre_done)?
            } else {
                (f64::from(target_w), policy.as_ref().is_none_or(|p| !p.is_calibrated()))
            };
            if self.lens_known && pre_uncalibrated {
                tracing::warn!(
                    "Grasp {}: preopen jaw opening unverified:gripper_uncalibrated — calibrate gripper_policy.jaw_opening to verify achieved jaw opening (using commanded {:.4} m)",
                    self.id,
                    effective_w,
                );
            }
            gate_pass = gate_pass.recheck_opening(effective_w)?;
            active_open_width_m = effective_w;
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PreOpen {
                decision: crate::rt_core::action_diag::DiagStr::Inline(
                    crate::rt_core::action_diag::ShortLabel::new_truncated("done"),
                ),
                pre_open_m: Some(target_w),
            });
            self.update_action_if_legacy(|a| {
                a.pre_open = Some("done".into());
                a.pre_open_m = Some(target_w);
            }).await;
        } else if let Some(reason) = pre_open_decision {
            if self.is_executor() {
                let d = self.sup.hub().intern_action_diag_str(self.id, &reason);
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PreOpen {
                    decision: d,
                    pre_open_m: None,
                });
            } else {
                self.update_action_if_legacy(|a| {
                    a.pre_open = Some(reason);
                }).await;
            }
        }

        // The vertical look-down route recenters after pre-open, as before.
        self.phase("descend", if !camera_down && tilt_deg > 0.0 { 0.75 } else { 0.65 }).await?;
        if !camera_down && tilt_deg == 0.0 {
            let recentred = self.recentre_and_report(&c, plane, close_h, &planned.request.label, &mut after, false).await?;
            if self.replace_recentre_view(&mut gate_views, recentred.as_deref())? {
                gate_pass = self.run_live_jaw_gate(
                    planned, &gate_views, height_span, active_open_width_m,
                    gripper_uncalibrated, max_w_cap, "post_recentre", None, None,
                ).await?;
            }
            self.phase("descend", 0.75).await?;
        }
        self.descend(&gate_pass, close_h, planned.request.approach, contact).await?;
        self.close_and_lift().await
    }

    pub(super) async fn close_and_lift(&self) -> Result<(bool, Option<f32>), Stop> {
        let s = &self.setup;
        if let Some(close_torque_nm) = self.close_torque_nm {
            tracing::info!(grasp_id = self.id, close_torque_nm, "Grasp requested a closing torque limit");
        }
        let closed = self.gripper_phase_with_torque("close", 0.8, GripperCommand::Close, self.close_torque_nm).await?;
        if let Some(w) = self.held_width_m().await {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeldWidth { held_width_m: w });
            self.update_action_if_legacy(|a| a.held_width_m = Some(w)).await;
        }
        let holding = closed.holding == Some(true);
        let lift_to = |p: Vec3| GoalSpec::Absolute { p: [p[0], p[1], s.table_z_m + s.lift_height_m], r: None };
        if !holding {
            self.gripper_phase("release", 0.85, GripperCommand::Open).await?;
            self.phase("lift", 0.9).await?;
            let p = self.tcp_pose().await.p;
            self.move_arm_in(GoalFrame::Tcp, "lift", lift_to(p), s.descend_speed_mps).await?;
            return Err(fail("NOT_HOLDING", format!("Jaws closed without holding the object (gap {:.2} rad)", closed.gripper_gap_rad.unwrap_or(0.0))));
        }
        self.phase("lift", 0.9).await?;
        let p = self.tcp_pose().await.p;
        self.move_arm_in(GoalFrame::Tcp, "lift", lift_to(p), s.descend_speed_mps).await?;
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
        let regrip = self.gripper_phase_with_torque("regrip", 0.95, GripperCommand::Close, self.close_torque_nm).await?;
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

    /// `holding` after `post_lift_settle_ms` from the measured gripper joint, with the gripper policy's rule
    /// (matching GripperMotion in motion.rs). Returns (holding, gap).
    async fn holding_now(&self) -> Result<(bool, f32), Stop> {
        self.holding_now_fenced(None).await
    }

    /// Revision-fenced variant of [`Self::holding_now`]: when `fence` is `Some(rev)`, verifies
    /// all five adaptive revisions on every settle poll iteration on both Legacy and RT Executor
    /// owners (0 `SupervisorLock` on `OWNER_EXECUTOR`).
    async fn holding_now_fenced(
        &self,
        fence: Option<crate::grasp_select::AdaptiveRevisions>,
    ) -> Result<(bool, f32), Stop> {
        let confirm_start = Instant::now();
        let until = confirm_start + Duration::from_millis(self.setup.post_lift_settle_ms);
        let strict_adaptive = fence.is_some();
        let mut taus = Vec::new();
        let mut loads = Vec::new();
        let mut vels = Vec::new();
        let mut last_j7_ts: Option<Instant> = None;
        let mut last_j7_seq: Option<u64> = None;
        let mut last_fresh_gap: Option<f32> = None;
        loop {
            self.check().await?;
            let (gap, tau, load, vel, policy, feedback_fresh, torque_feedback, load_feedback, driver_present, sample_ts, sample_seq) = if self.is_executor() {
                let Some(env) = self.sup.hub().prep_env() else {
                    return Err(fail("OBSERVATION_UNAVAILABLE", "No published planning environment"));
                };
                if let Some(rev) = fence {
                    Self::check_adaptive_revisions("lift_confirm", &env, rev)?;
                }
                let Some(snap) = self.sup.hub().latest() else {
                    return Err(fail("OBSERVATION_UNAVAILABLE", "No published telemetry snapshot"));
                };
                let Some(policy) = env.config.gripper_policy.clone() else {
                    return Err(fail("UNSUPPORTED", "No gripper policy"));
                };
                let g_idx = env.config.gripper_index().unwrap_or(6);
                let dir = if policy.closed_rad >= policy.open_rad { 1.0 } else { -1.0 };
                let m_g = snap.rt.positions.get(g_idx).copied().unwrap_or(f32::NAN);
                let gap = (policy.closed_rad - m_g) * dir;
                let tau = snap.obs.torques.get(g_idx).copied().unwrap_or(0.0).abs();
                let load = snap
                    .obs
                    .loads
                    .as_ref()
                    .and_then(|l| l.get(g_idx).copied())
                    .unwrap_or(0.0)
                    .abs();
                let vel = snap.rt.velocities.get(g_idx).copied().unwrap_or(0.0);
                let j7_ts = snap.rt.feedback_instants.get(g_idx).copied().flatten();
                let j7_seq = if env.driver_present {
                    snap.rt.feedback_seqs.get(g_idx).copied()
                } else {
                    Some(snap.meta.seq)
                };
                let fresh = if env.driver_present {
                    let now = Instant::now();
                    !snap.rt.feedback_instants.is_empty()
                        && snap.rt.feedback_instants.iter().all(|t| {
                            t.is_some_and(|ts| now.saturating_duration_since(ts) <= Duration::from_millis(250))
                        })
                } else {
                    true
                };
                (gap, tau, load, vel, policy, fresh, env.has_torque_feedback, env.has_load_feedback, env.driver_present, j7_ts, j7_seq)
            } else {
                let inner = self.sup.inner().read().await;
                if let Some(rev) = fence {
                    if inner.calibration_revision != rev.calibration_revision {
                        return Err(fail(
                            "CALIBRATION_CHANGED",
                            "[lift_confirm] calibration changed during adaptive grasp",
                        ));
                    }
                    if inner.workspace_revision != rev.workspace_revision
                        || inner.grasp_setup_revision != rev.grasp_setup_revision
                        || inner.gripper_calib_revision != rev.gripper_calib_revision
                        || inner.power_budget_revision != rev.power_budget_revision
                    {
                        return Err(fail(
                            "PLAN_STALE",
                            "[lift_confirm] configuration changed during adaptive grasp",
                        ));
                    }
                }
                let Some(policy) = inner.config.gripper_policy.clone() else {
                    return Err(fail("UNSUPPORTED", "No gripper policy"));
                };
                let g_idx = inner.config.gripper_index().unwrap_or(6);
                let dir = if policy.closed_rad >= policy.open_rad { 1.0 } else { -1.0 };
                let m_g = inner.measured_positions.get(g_idx).copied().unwrap_or(f32::NAN);
                let gap = (policy.closed_rad - m_g) * dir;
                let tau = inner.torques.get(g_idx).copied().unwrap_or(0.0).abs();
                let load = inner.loads.get(g_idx).copied().unwrap_or(0.0).abs();
                let vel = inner.measured_velocities.get(g_idx).copied().unwrap_or(0.0);
                let j7_ts = inner.core.feedback().instants().get(g_idx).copied().flatten();
                let j7_seq = inner.core.feedback().seqs().get(g_idx).copied();

                let (torque_fb, load_fb) = if let Some(ref d) = inner.driver {
                    d.with_ref(|driver| {
                        let caps = driver.capabilities();
                        (caps.torque_feedback, caps.load_feedback)
                    })
                    .unwrap_or((false, false))
                } else {
                    (true, !inner.loads.is_empty())
                };
                let driver_present = inner.driver.is_some();
                let fresh = if driver_present {
                    inner.hardware_feedback_fresh(Duration::from_millis(250))
                } else {
                    true
                };

                (gap, tau, load, vel, policy, fresh, torque_fb, load_fb, driver_present, j7_ts, j7_seq)
            };
            let accept_sample = if strict_adaptive {
                if !feedback_fresh || !gap.is_finite() {
                    false
                } else if driver_present {
                    // Require fresh post-lift J7 observation distinct from previously recorded sample.
                    let post_lift = sample_ts.is_some_and(|ts| ts >= confirm_start);
                    let distinct_ts = sample_ts.is_some() && sample_ts != last_j7_ts;
                    let distinct_seq = sample_seq.is_some() && sample_seq != last_j7_seq;
                    post_lift && (distinct_ts || distinct_seq)
                } else {
                    sample_seq.is_none() || sample_seq != last_j7_seq
                }
            } else {
                true
            };
            if accept_sample {
                taus.push(f64::from(tau));
                loads.push(f64::from(load));
                vels.push(f64::from(vel));
                if sample_ts.is_some() {
                    last_j7_ts = sample_ts;
                }
                if sample_seq.is_some() {
                    last_j7_seq = sample_seq;
                }
                last_fresh_gap = Some(gap);
            }

            if Instant::now() >= until {
                let tau_median = if taus.is_empty() { 0.0 } else { median(&mut taus) };
                let load_median = if loads.is_empty() { 0.0 } else { median(&mut loads) };
                let vel_median = if vels.is_empty() { 0.0 } else { median(&mut vels) };
                let current_gap = if strict_adaptive {
                    if feedback_fresh && gap.is_finite() {
                        gap
                    } else {
                        last_fresh_gap.unwrap_or(f32::NAN)
                    }
                } else {
                    gap
                };
                let adaptive_fresh_ok = !strict_adaptive
                    || (feedback_fresh && !taus.is_empty() && current_gap.is_finite());

                let holding = adaptive_fresh_ok
                    && match policy.holding_mode {
                        HoldingMode::TorqueAndGap => {
                            torque_feedback
                                && current_gap >= policy.holding_gap_rad
                                && tau_median >= f64::from(policy.holding_torque_nm)
                        }
                        HoldingMode::PositionGap => {
                            feedback_fresh
                                && vel_median.abs() < motion::SETTLE_VEL
                                && current_gap >= policy.holding_gap_rad
                        }
                        HoldingMode::LoadAndGap => {
                            let req = policy.holding_load_fraction.unwrap_or(0.15) as f64;
                            feedback_fresh
                                && load_feedback
                                && current_gap >= policy.holding_gap_rad
                                && load_median >= req
                        }
                    };
                return Ok((holding, current_gap));
            }
            tokio::time::sleep(POLL).await;
        }
    }
}

pub(in crate::grasp) async fn run(
    sup: Arc<ArmSupervisor>,
    source: Arc<dyn DetectionSource>,
    id: u64,
    mut planned: PlannedGrasp,
    stamp: crate::supervisor::AdmissionStamp,
    deadline: Instant,
) {
    use crate::rt_core::requests::actions::{FinishState, HeldUpdate};
    let setup = planned.request.setup.clone();
    let cam = CamModel::assumed(&planned.input.arm, &setup, &planned.input.cam);
    // one mode reading per grasp: the preflight's, else read here
    let mode = match planned.mode.take() {
        Some(m) => m,
        None => source.mode_info().await,
    };
    let per_request = mode.as_ref().map(|m| m.per_request_pipelines).map_err(Clone::clone);
    let triggered = per_request == Ok(true);
    let depth_available = mode.as_ref().is_ok_and(|m| m.depth_available);
    let generation = mode.as_ref().ok().and_then(|m| m.models.as_ref()).map(|pm| pm.generation);
    let (instance_id, vision) = mode.map_or((None, Ok(None)), |m| (m.instance_id, m.vision));
    let ctx = MacroCtx {
        sup: sup.clone(), id, stamp, deadline, phase_timeout_s: setup.phase_timeout_s, timeout_code: "GRASP_TIMEOUT",
        timeout_message: format!("Grasp did not finish within {:.0} s", setup.timeout_s),
    };
    let contact_end_m = if ctx.is_executor() {
        sup.hub()
            .prep_env()
            .and_then(|e| e.config.effective_physical_contact_end_m())
    } else {
        sup.inner().read().await.config.effective_physical_contact_end_m()
    };
    let mut envelope = envelope_with_contact(planned.input.ws.as_ref(), &planned.input.cam, &cam.rec, contact_end_m);
    if matches!(planned.request.planner, super::Planner::Plugin(_)) && !envelope.contains(&planned.input.tcp_offset) {
        envelope.push(planned.input.tcp_offset);
    }
    let lens_known = planned.input.cam.offset_m.is_some();
    let orch = Orchestrator {
        ctx, source: source.clone(), setup, cam, envelope, tcp_offset: planned.input.tcp_offset,
        close_torque_nm: planned.request.close_torque_nm,
        triggered, lens_known, depth_available, generation, instance_id, last_inference_time_ms: Mutex::new(None), label_flips: Default::default(),
    };
    if orch.is_executor() {
        orch.emit_diag(crate::rt_core::action_diag::ActionDiagKind::Phase {
            phase: crate::rt_core::action_diag::ShortLabel::new_truncated("start"),
            progress: 0.0,
            iteration: None,
            error_px: None,
            at: Instant::now(),
        });
    }
    let result = if let Err(e) = per_request {
        Err(fail("DETECTION_UNAVAILABLE", format!("Cannot reach the vision provider: {e}")))
    } else if triggered {
        // Hold the camera at its active frame rate between triggers for this action.
        let hold = crate::measure_multiview::CameraHold::start(
            source.clone(), true, format!("armd-grasp-{id}"),
        ).await;
        let result = orch.run_selected(&planned).await;
        hold.release().await;
        result
    } else { match vision {
        // perception API 1 (rebot-vision 1.2): YOLO (both when ArUco was running) with inference
        // on for the duration, then the previous mode
        Ok(Some(prev)) => {
            let want = VisionMode { mode: grasp_mode(&prev.mode).to_string(), enabled: true };
            if want == prev {
                orch.run_selected(&planned).await
            } else {
                match source.set_vision_mode(&want).await {
                    Ok(()) => {
                        let r = orch.run_selected(&planned).await;
                        if let Err(e) = source.set_vision_mode(&prev).await {
                            tracing::warn!("Grasp could not restore vision mode {} (enabled {}): {e}", prev.mode, prev.enabled);
                        }
                        r
                    }
                    Err(e) => Err(fail("DETECTION_UNAVAILABLE", format!("Cannot switch the camera to {}: {e}", want.mode))),
                }
            }
        }
        // older detectors: inference on for the duration
        Ok(None) => {
            let enabled_by_us = match source.inference_enabled().await {
                Ok(true) => Ok(false),
                Ok(false) => source.set_inference(true).await.map(|_| true),
                Err(e) => Err(e),
            };
            let r = match &enabled_by_us {
                Ok(_) => orch.run_selected(&planned).await,
                Err(e) => Err(fail("DETECTION_UNAVAILABLE", format!("Cannot read the detection state: {e}"))),
            };
            if enabled_by_us == Ok(true) {
                if let Err(e) = source.set_inference(false).await { tracing::warn!("Grasp could not restore detection off: {e}"); }
            }
            r
        }
        Err(e) => Err(fail("DETECTION_UNAVAILABLE", format!("Cannot read the vision mode: {e}"))),
    } };
    let _ = source.set_mask_focus(None, [0.0; 4], 0).await;
    match result {
        Ok((holding, gap)) => {
            let held = if holding {
                let spill_safe = planned
                    .request
                    .setup
                    .spill_safe_labels
                    .iter()
                    .any(|s| s.eq_ignore_ascii_case(&planned.request.label));
                HeldUpdate::Set {
                    label: crate::model::HolderLabel::new(&planned.request.label),
                    spill_safe,
                }
            } else {
                HeldUpdate::Unchanged
            };
            let adaptive_rev = planned.adaptive.as_ref().map(|pa| pa.revisions);
            if let Err(refusal_code) = orch
                .ctx
                .finish_fenced(
                    FinishState::Done,
                    None,
                    None,
                    Some(holding),
                    gap,
                    held,
                    adaptive_rev,
                )
                .await
            {
                let msg = format!(
                    "[lift_confirm] finish refused on live parent before completion ({refusal_code})"
                );
                tracing::info!("Grasp {id} failed: {msg}");
                for _ in 0..5 {
                    orch.ctx
                        .finish(
                            FinishState::Failed,
                            Some(refusal_code),
                            Some(msg.clone()),
                            Some(false),
                            None,
                            HeldUpdate::Clear,
                        )
                        .await;
                    if !orch.ctx.alive().await {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            } else {
                tracing::info!(holding, gripper_gap_rad = gap, "Grasp {id} done");
            }
        }
        Err(Stop::Fail(code, message)) => {
            tracing::info!("Grasp {id} failed ({code}): {message}");
            let holding = if code == "NOT_HOLDING" || code == "DROPPED" {
                Some(false)
            } else {
                None
            };
            let held = if holding == Some(false) {
                HeldUpdate::Clear
            } else {
                HeldUpdate::Unchanged
            };
            orch.ctx
                .finish(
                    FinishState::Failed,
                    Some(&code),
                    Some(message),
                    holding,
                    None,
                    held,
                )
                .await;
        }
        Err(Stop::Cancelled) => {
            tracing::info!("Grasp {id} cancelled");
            orch.ctx
                .finish(
                    FinishState::Cancelled,
                    None,
                    None,
                    None,
                    None,
                    HeldUpdate::Unchanged,
                )
                .await;
        }
    }
    if !orch.ctx.is_executor() {
        let inner = sup.inner().read().await;
        if let Some(a) = inner.last_action.as_ref().filter(|a| a.id == id) {
            let code = a.code.as_deref().unwrap_or(if a.state == "done" { "OK" } else { &a.state });
            let worst = a.motions.iter().max_by(|x, y| x.track_mm.total_cmp(&y.track_mm));
            tracing::info!("Grasp {id} {code}: phase_ms {:?}, worst motion {:?}", a.phase_ms, worst);
        }
    }
}

// Private-seam unit test (`Orchestrator::holding_now`); move to tests/grasp/ once S6 adds `feature = "testing"`.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::grasp::BoxFuture;
    use crate::model::CameraMount;
    use crate::supervisor::SupervisorInner;

    struct DummyDetectionSource;
    impl DetectionSource for DummyDetectionSource {
        fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { Box::pin(async { Ok(true) }) }
        fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> { Box::pin(async { Ok(()) }) }
        fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> { Box::pin(async { Ok(None) }) }
    }

    #[tokio::test]
    async fn test_orchestrator_holding_now_load_and_gap_on_6dof() {
        let config = crate::model::ArmConfig::from_profile_file("profiles/so_arm101.json").expect("loads");
        let policy = config.gripper_policy.clone().expect("gripper_policy");

        let mut setup = GraspSetup::default();
        setup.post_lift_settle_ms = 10;

        let sup = Arc::new(ArmSupervisor::new(config));
        let (id, stamp) = {
            let mut inner = sup.inner().write().await;
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.commanded_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
            inner.measured_positions = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.5];
            inner.loads = vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.35];
            let stamp = inner.current_admission_stamp();
            let plan_in = inner.plan_input().unwrap();
            let admitted = inner.check_admission(stamp).unwrap();
            (SupervisorInner::begin_macro(admitted, "grasp", &plan_in, None).unwrap(), stamp)
        };

        let source = Arc::new(DummyDetectionSource);
        let cam = CamModel::assumed(&sup.inner().read().await.config.arm_model, &setup, &CameraMount::default());
        let ctx = MacroCtx {
            sup: sup.clone(),
            id,
            stamp,
            deadline: Instant::now() + Duration::from_secs(10),
            phase_timeout_s: setup.phase_timeout_s,
            timeout_code: "GRASP_TIMEOUT",
            timeout_message: "timeout".into(),
        };
        let orch = Orchestrator {
            ctx,
            close_torque_nm: None,
            source,
            setup: setup.clone(),
            cam,
            envelope: vec![],
            tcp_offset: [0.0; 3],
            triggered: false,
            lens_known: false,
            depth_available: false,
            generation: None, instance_id: None, last_inference_time_ms: Mutex::new(None), label_flips: Default::default(),
        };

        let (holding, gap) = orch.holding_now().await.expect("holding_now should succeed");
        assert!(holding);
        assert!((gap - 0.5).abs() < 1e-4);

        // Test held_width calculation on 6-DOF
        let held_width = {
            let inner = sup.inner().read().await;
            inner.config.gripper_policy.as_ref().map(|p| {
                let idx = inner.config.gripper_index().unwrap_or(6);
                let m = inner.measured_positions.get(idx).copied().unwrap_or(0.0);
                p.opening_m(m)
            })
        };
        assert_eq!(held_width, Some(policy.opening_m(0.5)));
    }
}
