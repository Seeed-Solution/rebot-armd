//! Vacuum suction grasp orchestrator (`active_tool.kind == "suction"`).
//!
//! Shares visual approach, `camera_down` / `v5` closed-loop centring, height estimation, and
//! `ContactGuard` descent with the jaw orchestrator, while replacing jaw-specific steps with:
//! - Full collision envelope (including both vacuum cup lips) on all non-vertical moves;
//! - Top-surface height targeting (`table_z_m + h - compress_m`, never `height_grasp_fraction`);
//! - Dual-cup long-axis J6 alignment vs fail-safe `Zone(1)` + 20 mm centre compensation;
//! - `PrePick` pump energization, rigid-envelope + compliant-lip-overtravel guarded `Descend`,
//!   `Dwell`, `Lift`, and sensor or FOV-gated Eye-in-Hand post-lift verification;
//! - Failure cleanup retains on E-Stop/Fault/SAFE-HOLD and otherwise releases with a full vent.

use std::time::{Duration, Instant};

use crate::estimate::{EstimateChain, SourceResult};
use crate::kinematics::{self, Vec3};
use crate::macro_action::{fail, ContactGuard, Stop};
use crate::motion::{self, GoalFrame, GoalSpec, MotionError, RelFrame, Speed};
use crate::tool_io::EndEffectorZone;

use super::probes::{align_guard, border_free_aim, frames_angle, Centred, BORDER_SHIFTS};
use super::tracking::GRASP_TRIGGER_WAIT_MS;
use super::{Orchestrator, POLL};
use crate::grasp::suction::{
    dual_long_axis_yaw_delta, evaluate_eye_in_hand_recheck, select_suction_plan,
    single_zone_world_shift, suction_compliant_descent, suction_descend_z_goal,
    suction_verify_action, SuctionGraspSpec, SuctionVerifyAction, SuctionVerifyMode,
    SuctionVerifyOutcome,
};
use crate::grasp::{
    approach_pose, box_centre, camera_down_pose, median, rescale_frame_to_cam, table_violation,
    transition_pose, DepthCache, DepthMeasurement, DetectionFrame, HeightSource, PlannedGrasp,
    Tracker, WidthSource, GRASP_PIPELINES, TABLE_CLEARANCE_M,
};

impl Orchestrator {
    /// Cancellable sleep polling `self.check()` every 20 ms so stop / E-stop / deadline
    /// interrupts `pre_pick`, `dwell`, and `post_lift_settle` promptly.
    async fn sleep_checked(&self, dur: Duration) -> Result<(), Stop> {
        let until = Instant::now() + dur;
        while Instant::now() < until {
            self.check().await?;
            let rem = until.saturating_duration_since(Instant::now());
            tokio::time::sleep(rem.min(POLL)).await;
        }
        self.check().await
    }

    /// Capture one fresh detection frame after `since + settle_delay_s` for post-lift visual
    /// verification. Unlike [`Self::fresh_match`], a frame with zero detections is valid
    /// (it indicates the original table spot is now empty).
    async fn fresh_frame_for_verify(
        &self,
        since: Instant,
        after: &mut Option<u64>,
    ) -> Result<DetectionFrame, Stop> {
        let not_before = since + Duration::from_secs_f64(self.setup.settle_delay_s);
        let started = Instant::now();
        let observe_until =
            started.max(not_before) + Duration::from_secs_f64(self.setup.lost_timeout_s.max(3.0));
        loop {
            self.check().await?;
            let source = self.source.clone();
            let a = *after;
            let triggered = self.triggered;
            let get = async move {
                if triggered {
                    tokio::time::sleep(not_before.saturating_duration_since(Instant::now())).await;
                    source
                        .trigger_with_focus(GRASP_PIPELINES, GRASP_TRIGGER_WAIT_MS, None)
                        .await
                } else {
                    source.next_frame(a, 200).await
                }
            };
            let next = tokio::select! {
                r = get => r,
                _ = async { loop { tokio::time::sleep(POLL).await; if !self.alive().await { break; } } } => return Err(Stop::Cancelled),
            };
            let mut frame = match next {
                Ok(Some(frame)) => frame,
                Ok(None) => {
                    if Instant::now() > observe_until {
                        return Err(fail(
                            "DETECTION_UNAVAILABLE",
                            "No fresh detection frame arrived for post-lift suction verification",
                        ));
                    }
                    continue;
                }
                Err(e) => {
                    return Err(fail(
                        "DETECTION_UNAVAILABLE",
                        format!("Detection source failed during suction verify: {e}"),
                    ));
                }
            };
            if !self.same_models(&frame) {
                return Err(fail("DETECTION_UNAVAILABLE", "model changed during grasp"));
            }
            rescale_frame_to_cam(&mut frame, &self.cam);
            *after = Some(frame.frame_id);
            if frame.captured_at < not_before {
                if Instant::now() > observe_until {
                    return Err(fail(
                        "DETECTION_UNAVAILABLE",
                        "No detection frame captured after suction verify pose settled",
                    ));
                }
                continue;
            }
            return Ok(frame);
        }
    }

    /// Only measured mask/depth dimensions prove sealing coverage. An axis-aligned
    /// detection box can vastly overestimate the width of a rotated narrow object.
    fn suction_object_span_m(
        &self,
        measured_width_m: Option<f64>,
        depth_meas: Option<&DepthMeasurement>,
    ) -> (Option<f64>, Option<f64>) {
        (depth_meas.and_then(|m| m.length_m),
         measured_width_m.or_else(|| depth_meas.and_then(|m| m.width_m)))
    }

    /// Base-frame XY angle (rad) of the object's long axis when reliable mask angle is present.
    fn suction_long_axis_rad(&self, c: &Centred, plane: f64) -> Option<f64> {
        let s = &self.setup;
        if align_guard(&c.last, &c.frames, self.cam.size).is_err() {
            return None;
        }
        let (alpha_deg, spread_deg) = frames_angle(&c.frames, s.align_min_angle_conf)?;
        if s.align_max_angle_spread_deg > 0.0 && spread_deg > s.align_max_angle_spread_deg {
            return None;
        }
        let px = self.cam.to_px(box_centre(&c.last.box_norm));
        let (ca, sa) = (alpha_deg.to_radians().cos(), alpha_deg.to_radians().sin());
        let p0 = self.cam.plane_point(&c.pose, px, plane)?;
        let p1 = self
            .cam
            .plane_point(&c.pose, [px[0] + 20.0 * ca, px[1] + 20.0 * sa], plane)?;
        let d = kinematics::sub(&p1, &p0);
        if d[0].hypot(d[1]) < 1e-6 {
            return None;
        }
        Some(d[1].atan2(d[0]))
    }

    /// Try to align J6 so the dual-cup baseline runs parallel to `theta_long_rad` (90° opposite
    /// to parallel-jaw closing). Returns `Ok(true)` when aligned (or already aligned), `Ok(false)`
    /// when J6 limits prevent alignment (so caller fail-safes to `Zone(1)`).
    async fn align_suction_long_axis(
        &self,
        theta_long_rad: f64,
        spec: &SuctionGraspSpec,
    ) -> Result<bool, Stop> {
        let pose = self.pose().await;
        let Some(delta0) = dual_long_axis_yaw_delta(&pose.r, theta_long_rad, spec) else {
            return Ok(false);
        };
        let (q_roll, lim, sign) = if self.is_executor() {
            match (self.sup.hub().prep_env(), self.sup.hub().latest()) {
                (Some(env), Some(snap)) => {
                    let roll_idx = env.config.arm_dof().saturating_sub(1);
                    let q_roll = f64::from(
                        snap.rt
                            .commanded_positions
                            .get(roll_idx)
                            .copied()
                            .unwrap_or(0.0),
                    );
                    let lim = env
                        .config
                        .limits
                        .get(roll_idx)
                        .cloned()
                        .unwrap_or_else(|| {
                            crate::model::JointLimit::new(
                                "roll",
                                -std::f32::consts::PI,
                                std::f32::consts::PI,
                                1.0,
                                1.0,
                            )
                        });
                    let sign = env
                        .config
                        .arm_model
                        .joint_map()
                        .get(roll_idx)
                        .map_or(1.0, |m| m.sign);
                    (q_roll, lim, sign)
                }
                _ => return Ok(false),
            }
        } else {
            let inner = self.sup.inner().read().await;
            let roll_idx = inner.config.arm_dof().saturating_sub(1);
            let q_roll = f64::from(inner.commanded_positions[roll_idx]);
            let lim = inner.config.limits[roll_idx].clone();
            let sign = inner
                .config
                .arm_model
                .joint_map()
                .get(roll_idx)
                .map_or(1.0, |m| m.sign);
            (q_roll, lim, sign)
        };
        let room = |t: f64| {
            let Some((lo, hi)) = lim.effective_planning_range() else {
                return false;
            };
            let q = q_roll + sign * t;
            q >= f64::from(lo) + 0.1 && q <= f64::from(hi) - 0.1
        };
        let pi = std::f64::consts::PI;
        let Some(turn) = [delta0, delta0 + pi, delta0 - pi]
            .into_iter()
            .filter(|t| room(*t))
            .min_by(|x, y| x.abs().total_cmp(&y.abs()))
        else {
            return Ok(false);
        };
        if turn.abs() >= 1e-3 {
            self.move_arm_in(
                GoalFrame::Tcp,
                "align",
                GoalSpec::Relative {
                    frame: RelFrame::Tool,
                    d: [0.0; 3],
                    dyaw: 0.0,
                    dpitch: 0.0,
                    droll: turn,
                    level: false,
                    auto_yaw: None,
                },
                self.setup.approach_speed_mps,
            )
            .await?;
        }
        Ok(true)
    }

    /// Guarded vertical suction descent using:
    /// - `rigid_envelope` against `table_z_m + TABLE_CLEARANCE_M`;
    /// - `SuctionCompliantDescent` (`floor_z_m - max_bellows_overtravel_m` ONLY for the compliant
    ///   bellows lips, unmodified `floor_z_m` for all rigid hardware);
    /// - 50 Hz J2/J3 `ContactGuard` (`descend_contact_stop_nm` or `spec.contact_stop_nm`).
    async fn descend_suction(
        &self,
        z_goal: f64,
        approach: crate::backlash::Request,
        spec: &SuctionGraspSpec,
    ) -> Result<(), Stop> {
        let s = &self.setup;
        let p = self.tcp_pose().await.p;
        let goal_tcp = [p[0], p[1], z_goal];

        // Pre-check rigid envelope against table clearance before installing.
        if !self.alive().await {
            return Err(Stop::Cancelled);
        }
        let snap = self.ctx.snapshot(self.deadline).await?;
        let input = snap
            .plan_input_in(GoalFrame::Tcp)
            .map_err(crate::macro_action::arm_fail)?;
        let goal_spec = if input.arm.arm_dof() == 5 {
            GoalSpec::AbsoluteEx {
                p: goal_tcp,
                r: None,
                auto_yaw: true,
            }
        } else {
            GoalSpec::Absolute {
                p: goal_tcp,
                r: None,
            }
        };
        let (goal, _) = motion::resolve_goal_ex(&input, &goal_spec);
        let goal_end = motion::goal_to_end(&goal, &input);
        if let Some(e) = table_violation(
            &input.arm.fk(&input.q0),
            &goal_end,
            &self.rigid_envelope,
            s.table_z_m,
        ) {
            if let MotionError::WorkspaceViolation { ref detail, .. } = e {
                if self.is_executor() {
                    self.sup
                        .hub()
                        .push_action_workspace_violation(self.id, (**detail).clone());
                } else {
                    self.sup
                        .inner()
                        .write()
                        .await
                        .set_action_workspace_violation(self.id, (**detail).clone());
                }
            }
            return Err(crate::macro_action::arm_fail(e.into()));
        }

        let table_bound = s.table_z_m + TABLE_CLEARANCE_M;
        let rules = crate::backlash::DescentRules {
            table: Some((self.rigid_envelope.clone(), table_bound)),
            ..crate::backlash::DescentRules::tcp_at(self.tcp_offset)
        };
        let final_approach = crate::macro_action::FinalApproach {
            use_: "grasp_final",
            request: approach,
            rules,
        };
        let lim = s
            .descend_contact_stop_nm
            .unwrap_or(spec.contact_stop_nm) as f32;
        let mut max_residual_nm = [0.0; crate::rt_core::mailbox::MAX_DOF];
        max_residual_nm[1] = lim;
        max_residual_nm[2] = lim;
        let guard = ContactGuard {
            max_residual_nm,
            stop_code: None,
        };
        let compliant = suction_compliant_descent(self.tcp_offset, self.physical_contact_end_m, spec);

        let result = self
            .ctx
            .move_arm_staged_in_with_table_guarded_compliant(
                GoalFrame::Tcp,
                "descend",
                goal_spec,
                Speed {
                    linear: s.descend_speed_mps,
                    angular: motion::DEFAULT_ANGULAR_RPS,
                },
                Some(final_approach),
                Some((self.rigid_envelope.clone(), table_bound)),
                Some(guard),
                Some(compliant),
            )
            .await
            .map_err(|(stop, _)| stop);

        if !self.is_executor() {
            let mut inner = self.sup.inner().write().await;
            let watch = match &result {
                Ok((_, w)) => *w,
                Err(_) => inner
                    .macro_run
                    .as_ref()
                    .filter(|m| m.id == self.id && m.child.guard == Some(guard))
                    .and_then(|m| m.ticket())
                    .and_then(|t| inner.macro_child_watch(t))
                    .unwrap_or_default(),
            };
            let contact_h = watch
                .contact_joint
                .map(|_| watch.contact_tcp_z_m.unwrap_or(f64::NAN) - s.table_z_m);
            inner.update_action(self.id, |a| {
                a.descend_peak_residual_nm = watch.peak_residual_nm;
                a.descend_peak_tracking_rad = watch.peak_tracking_rad;
                if let Some(h) = contact_h {
                    a.descend_contact = Some(true);
                    a.descend_contact_height_m = Some(h as f32);
                }
            });
            if let Some(h) = contact_h {
                tracing::info!(
                    "Suction grasp {}: contact during descent at {h:.3} m above table",
                    self.id
                );
                inner.approach_interrupted(self.id, "contact");
            }
        } else {
            let watch = match &result {
                Ok((_, w)) => *w,
                Err(_) => self
                    .sup
                    .hub()
                    .latest()
                    .map(|s| s.rt.owner.macro_state)
                    .filter(|m| m.active_id == self.id)
                    .map(|m| m.child_watch)
                    .unwrap_or_default(),
            };
            let contact_h = watch
                .contact_joint
                .map(|_| watch.contact_tcp_z_m.unwrap_or(f64::NAN) - s.table_z_m);
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::DescendContact {
                peak_residual_nm: watch.peak_residual_nm,
                peak_tracking_rad: watch.peak_tracking_rad,
                contact_height_m: contact_h.map(|h| h as f32),
            });
            if let Some(h) = contact_h {
                tracing::info!(
                    "Suction grasp {}: contact during descent at {h:.3} m above table",
                    self.id
                );
                self.emit_diag(
                    crate::rt_core::action_diag::ActionDiagKind::ApproachInterrupted {
                        reason: crate::rt_core::action_diag::ShortLabel::new_truncated("contact"),
                    },
                );
            }
        }
        result.map(|_| ())
    }

    /// Execute the full suction grasp pipeline (Stages 3 & 4).
    pub(super) async fn run_suction(
        &self,
        planned: &PlannedGrasp,
    ) -> Result<(bool, Option<f32>), Stop> {
        let Some(rt) = self.sup.tool_io() else {
            return Err(fail(
                "TOOL_IO_NOT_READY",
                "Suction tool I/O runtime is not attached",
            ));
        };
        let obs = rt.observation();
        if obs.link != "ready" {
            return Err(fail(
                "TOOL_IO_NOT_READY",
                format!("Suction tool I/O is not ready (link={})", obs.link),
            ));
        }

        let s = &self.setup;
        let spec = s.suction_spec();
        let camera_down = planned.camera_down;
        let pose0 = self.pose().await;
        let tcp0 = self.tcp_pose().await;

        let depth = self.triggered
            && self.depth_available
            && self.lens_known
            && (s.height_sources.contains(&HeightSource::Depth)
                || s.height_record.contains(&HeightSource::Depth));
        let (depth_cache, start_frame_id) = if depth {
            self.depth_start_frame(planned, &pose0).await
        } else {
            (DepthCache::default(), None)
        };

        // 1. Coarse approach (skips jaw `open`; uses full collision envelope including cup lips).
        self.phase("approach", 0.1).await?;
        let target = planned.target;
        let is_5dof = self.arm_dof().await == 5;
        let r_ref_p = if camera_down { &pose0.p } else { &tcp0.p };
        let r_ref = if is_5dof {
            motion::apply_auto_yaw(r_ref_p, &target, pose0.r)
        } else {
            pose0.r
        };
        let goal = if camera_down {
            camera_down_pose(&r_ref, &target, s, &self.cam, &self.envelope)
        } else {
            approach_pose(&r_ref, &target, s)
        };
        if camera_down {
            let height = goal.p[2] - s.table_z_m;
            if height > s.approach_height_m + 1e-6 {
                if self.is_executor() {
                    self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::AcquireHeight {
                        height_m: height as f32,
                    });
                } else {
                    self.sup
                        .inner()
                        .write()
                        .await
                        .set_action_acquire_height(self.id, height as f32);
                }
            }
        }
        let approach_frame = if camera_down {
            GoalFrame::EndLink
        } else {
            GoalFrame::Tcp
        };
        let done = self
            .move_arm_in(
                approach_frame,
                "approach",
                GoalSpec::Absolute {
                    p: goal.p,
                    r: Some(goal.r),
                },
                s.approach_speed_mps,
            )
            .await?;

        // 2. Closed-loop visual centring.
        self.phase("centring", 0.3).await?;
        self.set_mask_focus(
            Some(planned.request.label.clone()),
            planned.request.box_norm,
            2000,
        )
        .await;
        let grip_px = self.cam.to_px(s.grip_pixel_norm);
        let (aim_px, aim_name) = if camera_down {
            ([self.cam.cx, self.cam.cy], "the image centre")
        } else {
            (grip_px, "the grip point")
        };
        let initial_plane = s.table_z_m + s.grasp_height_m;
        let pose = self.pose().await;
        let predicted = self
            .cam
            .project(&pose, &target)
            .map(|p| self.cam.to_norm(p))
            .unwrap_or(s.grip_pixel_norm);
        let mut tracker = Tracker {
            label: planned.request.label.clone(),
            predicted: planned.request.box_norm,
            gate_px: s.acquire_dist_px,
        };
        let depth_at = |p: &kinematics::Pose| {
            kinematics::dot(
                &kinematics::column(&self.cam.rotation(p), 2),
                &kinematics::sub(&target, &self.cam.origin(p)),
            )
        };
        tracker.predict_at_scaled(predicted, depth_at(&pose0) / depth_at(&pose));
        let mut after = start_frame_id;
        let (mut c, mut c_since) = self
            .centre(
                "centring",
                0.3,
                &mut tracker,
                aim_px,
                aim_name,
                initial_plane,
                done.at,
                &mut after,
                s.max_iterations,
                true,
            )
            .await?;

        let mut centred_at = aim_px;
        for attempt in 0..BORDER_SHIFTS {
            let Some(inner) = border_free_aim(
                &c.frames,
                centred_at,
                self.cam.size,
                s.centre_tol_px + 4.0,
                attempt,
            ) else {
                break;
            };
            (c, c_since) = self
                .centre(
                    "centring",
                    0.3,
                    &mut tracker,
                    inner,
                    "the border-free aim",
                    initial_plane,
                    Instant::now(),
                    &mut after,
                    s.max_iterations,
                    true,
                )
                .await?;
            centred_at = inner;
        }
        let shifted = centred_at != aim_px;
        let last = c.last.clone();

        // 3. Height estimation -> TOP SURFACE height (NEVER `h * height_grasp_fraction`).
        let (depth_meas, depth_why) = if depth {
            match self
                .depth_overhead(&planned.request.label, &mut c, c_since, &mut after, &pose0, depth_cache)
                .await
            {
                Ok((m, _fresh_w)) => (Some(m), "no_measurement"),
                Err(why) => (None, why),
            }
        } else {
            (None, "unavailable")
        };
        let depth_res = depth_meas.as_ref().ok_or(depth_why);

        let label = &planned.request.label;
        let record: Vec<HeightSource> = s
            .height_record
            .iter()
            .copied()
            .filter(|x| !s.height_sources.contains(x))
            .collect();
        let mut chain = EstimateChain::new();
        for src in &record {
            let (name, value, r) = if *src == HeightSource::Depth {
                self.depth_source(depth, depth_res)
            } else {
                self.prior_source(label)
            };
            chain.offer(&name, value, r, true);
        }
        self.write_estimates(&chain).await;
        let mut reasons: Vec<String> = Vec::new();
        for src in &s.height_sources {
            if chain.done() {
                break;
            }
            if *src == HeightSource::Prior && chain.vetoed() {
                continue;
            }
            let (name, value, r) = match src {
                HeightSource::Depth => self.depth_source(depth, depth_res),
                HeightSource::Prior => self.prior_source(label),
                HeightSource::Probe => match self.probe_height(&c, label, &mut after).await {
                    Ok((Ok((h, source)), _ev)) => (source.to_string(), None, SourceResult::Accept(h)),
                    Ok((Err(reason), _ev)) => ("probe".to_string(), None, SourceResult::Reject(reason)),
                    Err(Stop::Fail(code, msg)) if code == "OBJECT_TOO_TALL" => {
                        ("probe".to_string(), None, SourceResult::Veto(Stop::Fail(code, msg)))
                    }
                    Err(stop) => return Err(stop),
                },
            };
            if let (SourceResult::Reject(reason), false) = (&r, *src == HeightSource::Depth) {
                reasons.push(reason.clone());
            }
            chain.offer(&name, value, r, false);
            self.write_estimates(&chain).await;
        }
        let chosen = match chain.finish() {
            Ok((chosen, _)) => chosen,
            Err((stop, _)) => return Err(stop),
        };

        let object_top_h = match chosen {
            Some((h, source)) => {
                let src_label = if source.starts_with("depth") {
                    "depth".to_string()
                } else {
                    source
                };
                if self.is_executor() {
                    self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::HeightDecision {
                        source: crate::rt_core::action_diag::ShortLabel::new_truncated(&src_label),
                        object_height_m: Some(h as f32),
                        reason: None,
                    });
                } else {
                    self.update_action_if_legacy(|a| {
                        a.height_source = Some(src_label);
                        a.object_height_m = Some(h as f32);
                    })
                    .await;
                }
                h.max(0.0)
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
                    })
                    .await;
                }
                s.grasp_height_m.max(0.0)
            }
        };
        let plane = s.table_z_m + object_top_h;
        let z_goal = suction_descend_z_goal(s.table_z_m, object_top_h, &spec);
        let close_h_diag = (z_goal - s.table_z_m) as f32;
        self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::CloseHeight {
            close_height_m: close_h_diag,
        });
        self.update_action_if_legacy(|a| a.close_height_m = Some(close_h_diag))
            .await;

        // 4. Border shift / camera-down -> tool-vertical transition (full collision envelope).
        if shifted && !camera_down {
            self.phase("shift", 0.5).await?;
            let mut xs: Vec<f64> = c
                .frames
                .iter()
                .map(|d| self.cam.to_px(box_centre(&d.box_norm))[0])
                .collect();
            let mut ys: Vec<f64> = c
                .frames
                .iter()
                .map(|d| self.cam.to_px(box_centre(&d.box_norm))[1])
                .collect();
            let centre = [median(&mut xs), median(&mut ys)];
            let tcp_c = motion::end_to_tcp(&c.pose, &self.tcp_offset);
            let under = |z: f64| self.cam.project(&c.pose, &[tcp_c.p[0], tcp_c.p[1], z]);
            let aim = match (under(plane), under(s.table_z_m)) {
                (Some(m), Some(m0)) => [aim_px[0] + m[0] - m0[0], aim_px[1] + m[1] - m0[1]],
                _ => aim_px,
            };
            let (Some(pt), Some(pg)) = (
                self.cam.plane_point(&c.pose, centre, plane),
                self.cam.plane_point(&c.pose, aim, plane),
            ) else {
                return Err(fail(
                    "CENTRING_FAILED",
                    "Border shift cannot be mapped onto the table plane",
                ));
            };
            let d = [pt[0] - pg[0], pt[1] - pg[1], 0.0];
            self.move_arm_in(
                GoalFrame::Tcp,
                "shift",
                GoalSpec::Relative {
                    frame: RelFrame::Base,
                    d,
                    dyaw: 0.0,
                    dpitch: 0.0,
                    droll: 0.0,
                    level: false,
                    auto_yaw: None,
                },
                s.approach_speed_mps,
            )
            .await?;
        }

        let obj_table_base: Vec3 = if camera_down {
            self.phase("transition", 0.5).await?;
            let Some((t, tr_goal)) = transition_pose(
                &c.pose,
                self.cam.to_px(box_centre(&last.box_norm)),
                plane,
                s,
                &self.cam,
            ) else {
                return Err(fail(
                    "CENTRING_FAILED",
                    "The target ray does not meet the table plane",
                ));
            };
            let done = self
                .move_arm_in(
                    GoalFrame::Tcp,
                    "transition",
                    GoalSpec::Absolute {
                        p: tr_goal.p,
                        r: Some(tr_goal.r),
                    },
                    s.approach_speed_mps,
                )
                .await?;
            self.recheck(
                &planned.request.label,
                &last,
                &t,
                grip_px,
                done.at,
                &mut after,
                planned.multiview.as_ref(),
            )
            .await?;
            [t[0], t[1], s.table_z_m]
        } else {
            let p_tcp = self.tcp_pose().await.p;
            [p_tcp[0], p_tcp[1], s.table_z_m]
        };

        // 5. Measure object span & decide Dual (`All`) vs Fail-Safe Single (`Zone(1)` + 20 mm shift).
        let mut wchain = EstimateChain::new();
        let width_of = |src: WidthSource| -> SourceResult {
            let r = match src {
                WidthSource::Mask => self.mask_width_m(&c, plane),
                WidthSource::Depth => match depth_res {
                    Ok(m) => m.width_m.ok_or("no_width"),
                    Err(why) => Err(if depth { why } else { "unavailable" }),
                },
            };
            match r {
                Ok(w) => SourceResult::Accept(w),
                Err(why) => SourceResult::Reject(why.into()),
            }
        };
        for src in &s.width_sources {
            if wchain.done() {
                break;
            }
            wchain.offer(src.name(), None, width_of(*src), false);
        }
        let (chosen_width, width_entries) = match wchain.finish() {
            Ok(r) => r,
            Err((_, e)) => (None, e),
        };
        let measured_width_m = chosen_width.map(|(w, _)| w);
        self.emit_estimates(
            crate::rt_core::action_diag::EstimateListKind::Width,
            &width_entries,
        );
        self.update_action_if_legacy(|a| {
            a.width_estimates = width_entries;
            if let Some(w) = measured_width_m {
                a.grasp_width_m = Some(w as f32);
            }
        })
        .await;

        let (obj_len_m, obj_wid_m) =
            self.suction_object_span_m(measured_width_m, depth_meas.as_ref());
        let theta_long_rad = if s.align_j6 {
            self.suction_long_axis_rad(&c, plane)
        } else {
            None
        };

        // Probe dual eligibility before rotating J6.
        let initial_plan =
            select_suction_plan(obj_len_m, obj_wid_m, theta_long_rad, true, &spec)
                .map_err(|msg| fail("OBJECT_TOO_SMALL_FOR_SUCTION", msg))?;

        self.phase("align", 0.55).await?;
        let j6_aligned_long = if initial_plan.zone == EndEffectorZone::All {
            if let Some(theta) = theta_long_rad {
                self.align_suction_long_axis(theta, &spec).await?
            } else {
                false
            }
        } else {
            false
        };

        let zone_plan =
            select_suction_plan(obj_len_m, obj_wid_m, theta_long_rad, j6_aligned_long, &spec)
                .map_err(|msg| fail("OBJECT_TOO_SMALL_FOR_SUCTION", msg))?;
        tracing::info!(
            "Suction grasp {}: selected {:?} ({}; len={:?}, wid={:?})",
            self.id,
            zone_plan.zone,
            zone_plan.reason,
            obj_len_m,
            obj_wid_m
        );

        // If degraded to single zone, shift the chosen cup over the target centre (and skip
        // `recentre` which would pull back toward the midpoint).
        if zone_plan.zone != EndEffectorZone::All {
            let r_now = self.pose().await.r;
            let shift_d = single_zone_world_shift(&r_now, &zone_plan.single_zone_offset_end_m);
            if shift_d[0].hypot(shift_d[1]) > 1e-4 {
                self.phase("zone_shift", 0.58).await?;
                self.move_arm_in(
                    GoalFrame::Tcp,
                    "zone_shift",
                    GoalSpec::Relative {
                        frame: RelFrame::Base,
                        d: shift_d,
                        dyaw: 0.0,
                        dpitch: 0.0,
                        droll: 0.0,
                        level: false,
                        auto_yaw: None,
                    },
                    s.approach_speed_mps,
                )
                .await?;
            }
        }

        // 6. Energize pump -> Descend -> Dwell -> Lift -> Verify, with guaranteed vent cleanup
        //    on any failure or non-E-Stop cancellation.
        let res = self
            .run_suction_energized(
                planned,
                &rt,
                &spec,
                zone_plan.zone,
                z_goal,
                obj_table_base,
                &mut after,
            )
            .await;

        match res {
            Ok(held) => Ok((held, None)),
            Err(stop) => {
                rt.cleanup_after_failure(&self.sup, spec.vent_ms).await;
                Err(stop)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    async fn run_suction_energized(
        &self,
        planned: &PlannedGrasp,
        rt: &crate::tool_io::ToolIoRuntime,
        spec: &SuctionGraspSpec,
        zone: EndEffectorZone,
        z_goal: f64,
        obj_table_base: Vec3,
        after: &mut Option<u64>,
    ) -> Result<bool, Stop> {
        let s = &self.setup;

        // 6a. PrePick: energize pump before contact.
        self.phase("pre_pick", 0.62).await?;
        let obs = rt.observation();
        if obs.link != "ready" {
            return Err(fail(
                "TOOL_IO_NOT_READY",
                format!("Suction tool I/O lost readiness before pre_pick (link={})", obs.link),
            ));
        }
        rt.handle()
            .engage(zone, Some(0))
            .await
            .map_err(|e| fail("TOOL_IO_ERROR", format!("Suction engage failed: {e}")))?;
        if spec.pre_pick_ms > 0 {
            self.sleep_checked(Duration::from_millis(u64::from(spec.pre_pick_ms)))
                .await?;
        }

        // 6b. Vertical Descend under rigid/compliant workspace split + 50 Hz ContactGuard.
        self.phase("descend", 0.70).await?;
        self.descend_suction(z_goal, planned.request.approach, spec)
            .await?;

        // 6c. Dwell for vacuum seal establishment.
        self.phase("dwell", 0.80).await?;
        if spec.dwell_ms > 0 {
            self.sleep_checked(Duration::from_millis(u64::from(spec.dwell_ms)))
                .await?;
        }

        // 6d. Lift cleanly above table (full envelope).
        self.phase("lift", 0.88).await?;
        let p = self.tcp_pose().await.p;
        let lift_done = self
            .move_arm_in(
                GoalFrame::Tcp,
                "lift",
                GoalSpec::Absolute {
                    p: [p[0], p[1], s.table_z_m + s.lift_height_m],
                    r: None,
                },
                s.descend_speed_mps,
            )
            .await?;

        // 6e. Post-lift verification (sensor priority -> FOV-gated Eye-in-Hand recheck -> open_loop).
        self.phase("verify", 0.94).await?;
        if s.post_lift_settle_ms > 0 {
            self.sleep_checked(Duration::from_millis(s.post_lift_settle_ms))
                .await?;
        }

        let io_obs = rt.observation();
        if io_obs.link != "ready" {
            return Err(fail(
                "TOOL_IO_NOT_READY",
                format!("Suction tool I/O disconnected during lift (link={})", io_obs.link),
            ));
        }
        if let Some(engaged) = io_obs.vacuum_engaged {
            if engaged {
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                    kind: crate::rt_core::action_diag::PostLiftKind::Held,
                    gripper_gap_rad: None,
                });
                self.update_action_if_legacy(|a| a.post_lift = Some("held".into()))
                    .await;
                return Ok(true);
            } else {
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                    kind: crate::rt_core::action_diag::PostLiftKind::Dropped,
                    gripper_gap_rad: None,
                });
                self.update_action_if_legacy(|a| a.post_lift = Some("dropped".into()))
                    .await;
                return Err(fail(
                    "DROPPED",
                    "Suction pressure sensor reports no vacuum hold after lift",
                ));
            }
        }

        if spec.verify_mode == SuctionVerifyMode::OpenLoop {
            self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                kind: crate::rt_core::action_diag::PostLiftKind::Held,
                gripper_gap_rad: None,
            });
            self.update_action_if_legacy(|a| a.post_lift = Some("held".into()))
                .await;
            return Ok(true);
        }

        // Sensorless Eye-in-Hand verification: move so P_obj,table enters safe FOV with parallax.
        let verify_done = match suction_verify_action(s.camera_tilt_deg) {
            SuctionVerifyAction::CameraDownRecheck => {
                let r_now = self.pose().await.r;
                let goal = camera_down_pose(&r_now, &obj_table_base, s, &self.cam, &self.envelope);
                self.move_arm_in(
                    GoalFrame::EndLink,
                    "verify",
                    GoalSpec::Absolute {
                        p: goal.p,
                        r: Some(goal.r),
                    },
                    s.approach_speed_mps,
                )
                .await?
            }
            SuctionVerifyAction::LateralShiftRecheck { shift_m } => {
                self.move_arm_in(
                    GoalFrame::Tcp,
                    "verify",
                    GoalSpec::Relative {
                        frame: RelFrame::Base,
                        d: [shift_m, 0.0, 0.0],
                        dyaw: 0.0,
                        dpitch: 0.0,
                        droll: 0.0,
                        level: false,
                        auto_yaw: None,
                    },
                    s.approach_speed_mps,
                )
                .await?
            }
        };
        let _ = lift_done;
        let verify_pose = self.pose().await;
        let frame = self.fresh_frame_for_verify(verify_done.at, after).await?;
        let match_radius_px = s.acquire_dist_px.max(40.0);
        match evaluate_eye_in_hand_recheck(
            &self.cam,
            &verify_pose,
            &obj_table_base,
            &frame.detections,
            &planned.request.label,
            match_radius_px,
            spec.verify_fov_margin_norm,
        ) {
            SuctionVerifyOutcome::Held { .. } => {
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                    kind: crate::rt_core::action_diag::PostLiftKind::Held,
                    gripper_gap_rad: None,
                });
                self.update_action_if_legacy(|a| a.post_lift = Some("held".into()))
                    .await;
                Ok(true)
            }
            SuctionVerifyOutcome::Dropped { match_dist_px, .. } => {
                self.emit_diag(crate::rt_core::action_diag::ActionDiagKind::PostLift {
                    kind: crate::rt_core::action_diag::PostLiftKind::Dropped,
                    gripper_gap_rad: None,
                });
                self.update_action_if_legacy(|a| a.post_lift = Some("dropped".into()))
                    .await;
                Err(fail(
                    "DROPPED",
                    format!(
                        "Target '{}' still detected on table after lift ({match_dist_px:.1} px from original spot)",
                        planned.request.label
                    ),
                ))
            }
            SuctionVerifyOutcome::OutOfFov { norm_uv } => Err(fail(
                "VERIFY_OUT_OF_FOV",
                format!(
                    "Original table spot projected outside safe FOV ({norm_uv:?}); refusing false-positive suction hold"
                ),
            )),
        }
    }
}
