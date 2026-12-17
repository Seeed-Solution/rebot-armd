//! Off-RT persistence worker thread and `CommonCommitWorker` backend.

use super::*;

/// Post-activation disk publication result reported by `armd-persist` via `PersistCmd::Published`.
pub(super) enum PersistPublishOutcome {
    Published,
    RenameError { message: String },
    DirFsyncUnconfirmed { warning: String },
}

pub(super) enum PersistCmd {
    Reserve {
        action_id: u64,
        base_revision: u64,
        connection_id: u64,
        lease_owner: Option<(crate::model::HolderLabel, u64)>,
        estop_epoch: u64,
        stop_gen: u64,
        deadline: Instant,
        new_policy: GripperPolicy,
        jaw_opening: Option<JawOpening>,
        probe: Option<Box<dyn Any + Send>>,
        code_buf: String,
        msg_buf: String,
    },
    VerifyAuthority {
        action_id: u64,
        reservation: Reservation,
        proposal: ConfigProposal,
        auth: super::requests::config::ConfigAuthContext,
        base_revision: u64,
        code_buf: String,
        msg_buf: String,
    },
    Fail {
        action_id: u64,
        code: String,
        message: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
    },
    Abort {
        action_id: u64,
        reservation: Reservation,
        code: String,
        message: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
    },
    Persisted {
        action_id: u64,
        reservation: Reservation,
        code_buf: String,
        msg_buf: String,
    },
    DirSyncFailed {
        action_id: u64,
        reservation: Reservation,
        warning: String,
        unused_policy: Option<GripperPolicy>,
        unused_jaw: Option<JawOpening>,
        msg_buf: String,
    },
    Activate {
        action_id: u64,
        reservation: Reservation,
        proposal: ConfigProposal,
        auth: super::requests::config::ConfigAuthContext,
        base_revision: u64,
        offset_rad: f32,
        new_policy: GripperPolicy,
        new_jaw: Option<JawOpening>,
        operator_revoked: bool,
        code_buf: String,
        msg_buf: String,
    },
    Published {
        action_id: u64,
        outcome: PersistPublishOutcome,
    },
}

// Zero-allocation RT reply enum; boxing `Reserved` would heap-allocate on `armd-control`.
#[allow(clippy::large_enum_variant)]
pub(super) enum PersistReply {
    Reserved {
        reservation: Option<(
            Reservation,
            ConfigProposal,
            super::requests::config::ConfigAuthContext,
        )>,
        policy: Option<GripperPolicy>,
        returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Verified {
        reservation: Option<Reservation>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Persisted {
        reservation: Option<Reservation>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Done {
        _returned_policy: Option<GripperPolicy>,
        _returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    Activated {
        activated_revision: u64,
        _returned_policy: Option<GripperPolicy>,
        _returned_jaw: Option<JawOpening>,
        _returned_code: Option<String>,
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
    PublishedAck {
        _returned_msg: Option<String>,
        _returned_warning: Option<String>,
        _returned_probe: Option<Box<dyn Any + Send>>,
    },
}

#[allow(clippy::too_many_arguments)]
pub(super) fn start_persist_worker(
    worker: super::prespawn::ParkedWorker,
    mut job_rx: Consumer<PendingZeroCheckPersist>,
    mut zero_check_stream_rx: super::stream::StreamConsumer<crate::supervisor::ZeroCheckStreamEvent>,
    zero_check_contexts: Arc<Mutex<ZeroCheckContextStore>>,
    mut cmd_tx: Producer<PersistCmd>,
    rep_rx: Arc<Mutex<Consumer<PersistReply>>>,
    mut watchdog_plan_tx: Producer<WatchdogParkPlan>,
    config_write_mutex: Arc<tokio::sync::Mutex<()>>,
    published_config: Arc<super::requests::config::PublishedConfigHub>,
    persist_stop: Arc<AtomicBool>,
    persist_official_untouched: Arc<AtomicBool>,
    publish_timed_out_action: Arc<AtomicU64>,
    publish_gate: Arc<PublishGate>,
    control_exited: Arc<AtomicBool>,
    persist_worker_exited: Arc<AtomicBool>,
    persist_exited_cv: Arc<(Mutex<bool>, Condvar)>,
    hub: Arc<StateHub>,
    terminal_capture: Option<Arc<crate::supervisor::terminal_capture::TerminalCaptureChannel>>,
    hooks: PersistTestHooks,
) -> std::io::Result<JoinHandle<()>> {
    fn mirror_persist_cmd_text(
        ch: Option<&crate::supervisor::terminal_capture::TerminalCaptureChannel>,
        cmd: &PersistCmd,
    ) {
        let Some(ch) = ch else {
            return;
        };
        match cmd {
            PersistCmd::Fail { action_id, message, .. }
            | PersistCmd::Abort { action_id, message, .. } => {
                ch.mirror_action_message(*action_id, message);
            }
            PersistCmd::DirSyncFailed {
                action_id, warning, ..
            } => {
                ch.mirror_action_durability_warning(*action_id, warning);
            }
            _ => {}
        }
    }

    struct ExitFlag(
        Arc<AtomicBool>,
        Arc<(Mutex<bool>, Condvar)>,
        Arc<StateHub>,
        Arc<Mutex<ZeroCheckContextStore>>,
    );
    impl Drop for ExitFlag {
        fn drop(&mut self) {
            self.3.lock().unwrap_or_else(|e| e.into_inner()).close_and_clear();
            self.0.store(true, Ordering::Release);
            *self.1 .0.lock().unwrap_or_else(|e| e.into_inner()) = true;
            self.1 .1.notify_all();
            self.2.wake();
        }
    }

    worker.start(move || {
        let hub_watch = Arc::clone(&hub);
        let hub_for_refresh = Arc::clone(&hub);
        let zero_check_contexts_worker = Arc::clone(&zero_check_contexts);
        let _exit_guard = ExitFlag(
            persist_worker_exited,
            persist_exited_cv,
            hub,
            zero_check_contexts,
        );
        let mut last_sent_watchdog_park: Option<(u64, u8)> = None;
        let push_cmd = |tx: &mut Producer<PersistCmd>, mut cmd: PersistCmd, stop: &AtomicBool, dead: &AtomicBool| -> bool {
            mirror_persist_cmd_text(terminal_capture.as_deref(), &cmd);
            match &mut cmd {
                PersistCmd::Fail { message, .. } | PersistCmd::Abort { message, .. } => {
                    *message = truncate_rt_diagnostic(std::mem::take(message), 256);
                }
                PersistCmd::DirSyncFailed { warning, .. } => {
                    *warning = truncate_rt_diagnostic(std::mem::take(warning), 256);
                }
                _ => {}
            }
            let mut pending = Some(cmd);
            while let Some(c) = pending.take() {
                if stop.load(Ordering::Acquire) || dead.load(Ordering::Acquire) || tx.is_abandoned() {
                    return false;
                }
                match tx.push(c) {
                    Ok(()) => return true,
                    Err(rtrb::PushError::Full(c)) => {
                        pending = Some(c);
                        thread::park_timeout(Duration::from_millis(1));
                    }
                }
            }
            true
        };
        let wait_reply = |rx: &Arc<Mutex<Consumer<PersistReply>>>, stop: &AtomicBool, dead: &AtomicBool| -> Option<PersistReply> {
            loop {
                if let Ok(rep) = rx.lock().unwrap_or_else(|e| e.into_inner()).pop() {
                    return Some(rep);
                }
                if stop.load(Ordering::Acquire) || dead.load(Ordering::Acquire) {
                    return None;
                }
                thread::park_timeout(Duration::from_millis(1));
            }
        };

        while !persist_stop.load(Ordering::Acquire) && !control_exited.load(Ordering::Acquire) {
            if let Some(snap) = hub_watch.latest() {
                let wd_gen = snap.rt.watchdog_park_pending_gen;
                if wd_gen != 0 {
                    let key = (wd_gen, snap.rt.watchdog_park_pending_attempt);
                    if last_sent_watchdog_park != Some(key) && !watchdog_plan_tx.is_full() {
                        tracing::warn!("Watchdog: lease expired while torqued, planning automatic park (gen={}, attempt={})", key.0, key.1);
                        let plan = match hub_watch.motion_config().and_then(|cfg| {
                            super::requests::motion::MotionPlanSnapshot::from_published(&snap, cfg)
                        }) {
                            Some(plan_snap) => match super::requests::motion::prepare_motion(
                                &plan_snap,
                                &super::requests::motion::MotionRequest::park(),
                            ) {
                                Ok(p) => Ok(p.slot),
                                Err(e) => {
                                    let mut msg = crate::safety::BoundedText::<160>::empty();
                                    let _ = core::fmt::write(&mut msg, format_args!("watchdog park could not be planned: {e}"));
                                    Err(msg)
                                }
                            },
                            None => Err(crate::safety::BoundedText::new("watchdog park snapshot or motion config unavailable")),
                        };
                        if let Err(ref reason) = plan {
                            tracing::warn!("Watchdog park plan failed (gen={}): {}", key.0, reason.as_str());
                        }
                        if watchdog_plan_tx.push(WatchdogParkPlan { generation: key.0, attempt: key.1, plan }).is_ok() {
                            last_sent_watchdog_park = Some(key);
                        }
                    }
                }
            }
            if hooks.pause_persist_worker.as_ref().is_some_and(|p| p.load(Ordering::Acquire)) {
                thread::park_timeout(Duration::from_millis(2));
                continue;
            }
            let mut next_job: Option<PendingZeroCheckPersist> = None;
            while let Some(sample) = zero_check_stream_rx.try_pop() {
                match sample.payload {
                    crate::supervisor::ZeroCheckStreamEvent::Discard { persist_ctx_id } => {
                        zero_check_contexts_worker
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .remove(persist_ctx_id);
                    }
                    crate::supervisor::ZeroCheckStreamEvent::Persist {
                        action_id,
                        offset_rad,
                        base_revision,
                        connection_id,
                        lease_owner,
                        estop_epoch,
                        stop_gen,
                        deadline,
                        persist_ctx_id,
                        worker_ticket: _,
                    } => {
                        let ctx = zero_check_contexts_worker
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .take(persist_ctx_id);
                        if let Some(ctx) = ctx {
                            next_job = Some(PendingZeroCheckPersist {
                                action_id,
                                offset_rad,
                                base_revision,
                                connection_id,
                                lease_owner,
                                estop_epoch,
                                stop_gen,
                                deadline,
                                ctx,
                            });
                            break;
                        }
                        let _ = push_cmd(
                            &mut cmd_tx,
                            PersistCmd::Fail {
                                action_id,
                                code: "PERSIST_FAILED".into(),
                                message: "Gripper zero-check persistence context unavailable".into(),
                                unused_policy: None,
                                unused_jaw: None,
                            },
                            &persist_stop,
                            &control_exited,
                        );
                        let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                        if hooks.exit_after_first_job {
                            break;
                        }
                    }
                }
            }
            let job = match next_job {
                Some(j) => j,
                None => match job_rx.pop() {
                    Ok(j) => j,
                    Err(_) => {
                        thread::park_timeout(Duration::from_millis(2));
                        continue;
                    }
                },
            };
            // Stop-aware AND deadline-bounded config write lock acquisition: teardown unparks
            // this thread and sets `persist_stop`, and exceeding `job.deadline` before reservation
            // settles the action + PR0B session cleanly as `DEADLINE_EXPIRED` without touching disk.
            let mut deadline_expired = false;
            let _cw = loop {
                if persist_stop.load(Ordering::Acquire) || control_exited.load(Ordering::Acquire) {
                    return;
                }
                if Instant::now() > job.deadline {
                    deadline_expired = true;
                    break None;
                }
                match config_write_mutex.try_lock() {
                    Ok(guard) => break Some(guard),
                    Err(_) => thread::park_timeout(Duration::from_millis(2)),
                }
            };
            if deadline_expired {
                let _ = push_cmd(
                    &mut cmd_tx,
                    PersistCmd::Fail {
                        action_id: job.action_id,
                        code: "DEADLINE_EXPIRED".into(),
                        message: "Gripper calibration persistence deadline expired before reservation".into(),
                        unused_policy: None,
                        unused_jaw: job.ctx.jaw_opening,
                    },
                    &persist_stop,
                    &control_exited,
                );
                let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                if hooks.exit_after_first_job {
                    break;
                }
                continue;
            }
            let _cw = _cw.expect("mutex guard acquired when deadline not expired");
            let auth_ok = job
                .ctx
                .operator_auth
                .as_ref()
                .is_none_or(|(a, tok)| !a.is_enforced() || a.is_operator(tok.as_deref()));
            if !auth_ok {
                let _ = push_cmd(
                    &mut cmd_tx,
                    PersistCmd::Fail {
                        action_id: job.action_id,
                        code: "OPERATOR_REQUIRED".into(),
                        message: "Operator session expired or locked before gripper calibration persisted".into(),
                        unused_policy: None,
                        unused_jaw: job.ctx.jaw_opening,
                    },
                    &persist_stop,
                    &control_exited,
                );
                let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                continue;
            }
            // Validate, build candidate GripperPolicy, and serialize JSON completely off `armd-control`.
            let candidate_policy = match SupervisorInner::validate_gripper_calibration_off_thread(
                job.ctx.base_gripper_policy.as_ref(),
                job.ctx.jaw_opening.as_ref(),
                job.ctx.gripper_limit.as_ref(),
                job.ctx.active_tool_is_stock,
                Some(job.offset_rad),
                job.ctx.jaw_opening.as_ref(),
            ) {
                Ok(p) => p,
                Err(e) => {
                    let _ = push_cmd(
                        &mut cmd_tx,
                        PersistCmd::Fail {
                            action_id: job.action_id,
                            code: "INVALID_CALIBRATION".into(),
                            message: e,
                            unused_policy: None,
                            unused_jaw: job.ctx.jaw_opening,
                        },
                        &persist_stop,
                        &control_exited,
                    );
                    let _ = wait_reply(&rep_rx, &persist_stop, &control_exited);
                    if hooks.exit_after_first_job { break; }
                    continue;
                }
            };
            let mut backend = ExecutorPersistBackend {
                cmd_tx: &mut cmd_tx,
                rep_rx: &rep_rx,
                published_config: &published_config,
                hub: &hub_for_refresh,
                terminal_capture: terminal_capture.as_deref(),
                persist_stop: &persist_stop,
                official_file_untouched: &persist_official_untouched,
                publish_timed_out_action: &publish_timed_out_action,
                publish_gate: &publish_gate,
                control_exited: &control_exited,
                hooks: &hooks,
                job,
                candidate_policy: Some(candidate_policy),
                new_policy: None,
                new_jaw: None,
                reservation: None,
                proposal: None,
                auth: None,
                official_path: None,
                activated: false,
                published: false,
            };
            let res = super::requests::config::run_common_commit_sync(&mut backend);
            drop(_cw);
            // FOLLOW-UP: other config domains (and legacy) still rename the candidate over the
            // official path before activation; propose the same `.pending` + rename-after-activate
            // ordering for them so a refused candidate never loads on restart.
            // Unlink `.pending` on any pre-activation failure or handback stop while the official
            // file is untouched; only an injected post-activation worker crash (`activated &&
            // !persist_stop`) leaves `.pending` behind for startup cleanup verification.
            let post_activation_crash = backend.activated
                && matches!(
                    res,
                    Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected)
                )
                && !persist_stop.load(Ordering::Acquire);
            if !backend.published && !post_activation_crash {
                backend.discard_pending();
            }
            if matches!(res, Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected))
                || hooks.exit_after_first_job
            {
                break;
            }
        }
    })
}


pub(super) struct ExecutorPersistBackend<'a> {
    pub(super) cmd_tx: &'a mut Producer<PersistCmd>,
    pub(super) rep_rx: &'a Arc<Mutex<Consumer<PersistReply>>>,
    pub(super) published_config: &'a Arc<super::requests::config::PublishedConfigHub>,
    pub(super) hub: &'a Arc<StateHub>,
    pub(super) terminal_capture: Option<&'a crate::supervisor::terminal_capture::TerminalCaptureChannel>,
    pub(super) persist_stop: &'a Arc<AtomicBool>,
    pub(super) official_file_untouched: &'a Arc<AtomicBool>,
    pub(super) publish_timed_out_action: &'a Arc<AtomicU64>,
    pub(super) publish_gate: &'a Arc<PublishGate>,
    pub(super) control_exited: &'a Arc<AtomicBool>,
    pub(super) hooks: &'a PersistTestHooks,
    pub(super) job: PendingZeroCheckPersist,
    pub(super) candidate_policy: Option<GripperPolicy>,
    pub(super) new_policy: Option<GripperPolicy>,
    pub(super) new_jaw: Option<JawOpening>,
    pub(super) reservation: Option<Reservation>,
    pub(super) proposal: Option<ConfigProposal>,
    pub(super) auth: Option<super::requests::config::ConfigAuthContext>,
    /// Official calibration path while the candidate sits at its `.pending` sibling.
    pub(super) official_path: Option<std::path::PathBuf>,
    /// Live activation succeeded on `armd-control`.
    pub(super) activated: bool,
    /// The candidate was renamed over `official_path` after activation.
    pub(super) published: bool,
}

pub(super) enum PublishPendingResult {
    /// Official rename and parent dir fsync succeeded and owner acknowledged `Published`.
    Published,
    /// Rename or dir fsync failed and owner acknowledged `Published` with that outcome.
    ReportedFailure,
    /// Control thread stopped or channel disconnected while reporting `Published`.
    WorkerDisconnected,
}

impl ExecutorPersistBackend<'_> {
    /// After the owner activated the candidate: hold `publish_gate` across
    /// `check stop -> rename -> dir fsync` so handback never transfers ownership while an official
    /// publish is in flight, then release the gate and report the outcome to the owner via
    /// `PersistCmd::Published`. A rename failure leaves the old file (restart loads the old
    /// calibration).
    pub(super) fn publish_pending(&mut self, mirror_to_action: bool) -> PublishPendingResult {
        let (outcome, result) = {
            let _publish_guard = self.publish_gate.enter();
            if self.persist_stop.load(Ordering::Acquire)
                || self.control_exited.load(Ordering::Acquire)
                || self.cmd_tx.is_abandoned()
            {
                return PublishPendingResult::WorkerDisconnected;
            }
            let Some(official) = self.official_path.clone() else {
                self.official_file_untouched.store(false, Ordering::Release);
                drop(_publish_guard);
                if !self.push_cmd_inner(
                    PersistCmd::Published {
                        action_id: self.job.action_id,
                        outcome: PersistPublishOutcome::Published,
                    },
                    mirror_to_action,
                ) {
                    return PublishPendingResult::WorkerDisconnected;
                }
                if !self.hooks.leave_final_reply_queued
                    && !matches!(self.wait_reply(), Some(PersistReply::PublishedAck { .. }))
                {
                    return PublishPendingResult::WorkerDisconnected;
                }
                return PublishPendingResult::Published;
            };
            let pending = crate::gripper_calib::pending_path_for(&official);
            // Official rename is about to start: the official file is no longer guaranteed untouched.
            self.official_file_untouched.store(false, Ordering::Release);
            if let Some(h) = self.hooks.before_publish_rename.as_ref() {
                h();
            }
            let rename_res = if self
                .hooks
                .fail_publish_rename_once
                .as_ref()
                .is_some_and(|f| f.swap(false, Ordering::AcqRel))
            {
                Err(std::io::Error::other("simulated official rename failure"))
            } else {
                std::fs::rename(&pending, &official)
            };
            match rename_res {
                Ok(()) => {
                    self.published = true;
                    let ds = crate::persist::PendingDirSync::for_path(&official);
                    let dir_outcome = if self
                        .hooks
                        .fail_publish_dir_sync_once
                        .as_ref()
                        .is_some_and(|f| f.swap(false, Ordering::AcqRel))
                    {
                        crate::persist::PublishOutcome::PublishedDurabilityUnconfirmed(
                            "simulated official dir fsync failure".into(),
                        )
                    } else {
                        match self.hooks.dir_sync_override.as_ref() {
                            Some(f) => ds.sync_with(|dir| f(dir)),
                            None => ds.sync_parent_dir(),
                        }
                    };
                    match dir_outcome {
                        crate::persist::PublishOutcome::Published => {
                            (PersistPublishOutcome::Published, PublishPendingResult::Published)
                        }
                        crate::persist::PublishOutcome::PublishedDurabilityUnconfirmed(w) => {
                            tracing::error!(
                                "Gripper calibration {} renamed but dir fsync failed: {w}",
                                official.display()
                            );
                            let warning = format!(
                                "Gripper calibration is active, but persistence is unconfirmed (directory fsync failed: {w})"
                            );
                            (
                                PersistPublishOutcome::DirFsyncUnconfirmed { warning },
                                PublishPendingResult::ReportedFailure,
                            )
                        }
                    }
                }
                Err(e) => {
                    tracing::error!(
                        "Activated gripper calibration not renamed over {} ({e}); the old calibration remains on disk",
                        official.display()
                    );
                    let message = format!(
                        "Activated gripper calibration failed to rename onto disk ({e}); the old calibration remains on disk"
                    );
                    (
                        PersistPublishOutcome::RenameError { message },
                        PublishPendingResult::ReportedFailure,
                    )
                }
            }
        };
        if !self.push_cmd_inner(
            PersistCmd::Published {
                action_id: self.job.action_id,
                outcome,
            },
            mirror_to_action,
        ) {
            return PublishPendingResult::WorkerDisconnected;
        }
        if !self.hooks.leave_final_reply_queued
            && !matches!(self.wait_reply(), Some(PersistReply::PublishedAck { .. }))
        {
            return PublishPendingResult::WorkerDisconnected;
        }
        result
    }

    /// Refusal or failure before the rename: unlink the candidate (a failed unlink is harmless,
    /// startup removes stale candidates).
    pub(super) fn discard_pending(&mut self) {
        let Some(official) = self.official_path.as_ref() else { return };
        let pending = crate::gripper_calib::pending_path_for(official);
        match std::fs::remove_file(&pending) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => tracing::warn!("Cannot remove gripper calibration candidate {}: {e}", pending.display()),
        }
    }

    pub(super) fn push_cmd(&mut self, cmd: PersistCmd) -> bool {
        self.push_cmd_inner(cmd, true)
    }

    pub(super) fn push_cmd_inner(&mut self, mut cmd: PersistCmd, mirror_to_action: bool) -> bool {
        if mirror_to_action {
            if let Some(ch) = self.terminal_capture {
                match &cmd {
                    PersistCmd::Fail { action_id, message, .. }
                    | PersistCmd::Abort { action_id, message, .. } => {
                        ch.mirror_action_message(*action_id, message);
                    }
                    PersistCmd::DirSyncFailed {
                        action_id, warning, ..
                    } => {
                        ch.mirror_action_durability_warning(*action_id, warning);
                    }
                    PersistCmd::Published { action_id, outcome }
                        if self.publish_timed_out_action.load(Ordering::Acquire) != *action_id =>
                    {
                        match outcome {
                            PersistPublishOutcome::Published => {}
                            PersistPublishOutcome::RenameError { message } => {
                                ch.mirror_action_message(*action_id, message);
                            }
                            PersistPublishOutcome::DirFsyncUnconfirmed { warning } => {
                                ch.mirror_action_durability_warning(*action_id, warning);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        match &mut cmd {
            PersistCmd::Fail { message, .. } | PersistCmd::Abort { message, .. } => {
                *message = truncate_rt_diagnostic(std::mem::take(message), 256);
            }
            PersistCmd::DirSyncFailed { warning, .. } => {
                *warning = truncate_rt_diagnostic(std::mem::take(warning), 256);
            }
            PersistCmd::Published { outcome, .. } => match outcome {
                PersistPublishOutcome::Published => {}
                PersistPublishOutcome::RenameError { message } => {
                    *message = truncate_rt_diagnostic(std::mem::take(message), 256);
                }
                PersistPublishOutcome::DirFsyncUnconfirmed { warning } => {
                    *warning = truncate_rt_diagnostic(std::mem::take(warning), 256);
                }
            },
            _ => {}
        }
        let mut pending = Some(cmd);
        while let Some(c) = pending.take() {
            if self.persist_stop.load(Ordering::Acquire)
                || self.control_exited.load(Ordering::Acquire)
                || self.cmd_tx.is_abandoned()
            {
                return false;
            }
            match self.cmd_tx.push(c) {
                Ok(()) => return true,
                Err(rtrb::PushError::Full(c)) => {
                    pending = Some(c);
                    thread::park_timeout(Duration::from_millis(1));
                }
            }
        }
        true
    }

    pub(super) fn wait_reply(&self) -> Option<PersistReply> {
        loop {
            if let Ok(rep) = self.rep_rx.lock().unwrap_or_else(|e| e.into_inner()).pop() {
                return Some(rep);
            }
            if self.persist_stop.load(Ordering::Acquire) || self.control_exited.load(Ordering::Acquire) {
                return None;
            }
            thread::park_timeout(Duration::from_millis(1));
        }
    }

    pub(super) fn op_auth_ok(&self) -> bool {
        self.job
            .ctx
            .operator_auth
            .as_ref()
            .is_none_or(|(a, tok)| !a.is_enforced() || a.is_operator(tok.as_deref()))
    }
}

impl super::requests::config::CommonCommitWorker for ExecutorPersistBackend<'_> {
    type Ok = ();
    type Err = super::requests::config::ZeroCheckCommitStop;
    const RUN_BLOCKING_ON_TOKIO: bool = false;

    fn dir_sync_override(&self) -> Option<super::requests::config::DirSyncOverride> {
        self.hooks.dir_sync_override.clone()
    }

    async fn reserve(&mut self) -> Result<(), Self::Err> {
        use super::requests::config::ZeroCheckCommitStop;
        let new_policy = self
            .candidate_policy
            .take()
            .expect("candidate_policy validated before reserve");
        let payload_probe = self
            .hooks
            .payload_drop_probe
            .as_ref()
            .and_then(|p| p.lock().ok().and_then(|mut g| g.take()));
        if !self.push_cmd(PersistCmd::Reserve {
            action_id: self.job.action_id,
            base_revision: self.job.base_revision,
            connection_id: self.job.connection_id,
            lease_owner: self.job.lease_owner,
            estop_epoch: self.job.estop_epoch,
            stop_gen: self.job.stop_gen,
            deadline: self.job.deadline,
            new_policy,
            jaw_opening: self.job.ctx.jaw_opening.clone(),
            probe: payload_probe,
            code_buf: String::with_capacity(64),
            msg_buf: String::with_capacity(160),
        }) {
            return Err(ZeroCheckCommitStop::WorkerDisconnected);
        }
        let Some(PersistReply::Reserved {
            reservation,
            policy,
            returned_jaw,
            _returned_code,
            _returned_msg,
            _returned_probe,
        }) = self.wait_reply()
        else {
            return Err(ZeroCheckCommitStop::WorkerDisconnected);
        };
        drop(_returned_code);
        drop(_returned_msg);
        drop(_returned_probe);
        match (reservation, policy) {
            (Some((r, p, a)), Some(pol)) => {
                self.reservation = Some(r);
                self.proposal = Some(p);
                self.auth = Some(a);
                self.new_policy = Some(pol);
                self.new_jaw = returned_jaw;
                Ok(())
            }
            (_, returned_policy) => {
                drop(returned_policy);
                drop(returned_jaw);
                Err(ZeroCheckCommitStop::Aborted)
            }
        }
    }

    async fn prepare_write_after_reserve(
        &mut self,
    ) -> Result<Option<crate::persist::PendingWrite>, Self::Err> {
        let mut pw = self.job.ctx.serialize_write(self.job.offset_rad);
        // Stage the candidate at `<official>.pending`; it reaches the official path only after
        // the owner's live activation check succeeded (see `publish_pending`).
        let pending = crate::gripper_calib::pending_path_for(&pw.path);
        self.official_path = Some(std::mem::replace(&mut pw.path, pending));
        self.official_file_untouched.store(true, Ordering::Release);
        Ok(Some(pw))
    }

    fn after_reserve_before_rename(&mut self) -> bool {
        self.hooks
            .after_grant_before_rename
            .as_ref()
            .is_some_and(|h| h())
    }

    async fn verify_authority_before_rename(&mut self) -> Result<(), Self::Err> {
        use super::requests::config::ZeroCheckCommitStop;
        if !self.op_auth_ok() {
            if let Some(reservation) = self.reservation.take() {
                let unused_policy = self.new_policy.take();
                let unused_jaw = self.new_jaw.take();
                let _ = self.push_cmd(PersistCmd::Abort {
                    action_id: self.job.action_id,
                    reservation,
                    code: "OPERATOR_REQUIRED".into(),
                    message: "Operator session expired or locked before gripper calibration persisted"
                        .into(),
                    unused_policy,
                    unused_jaw,
                });
                if !self.hooks.leave_final_reply_queued {
                    let _ = self.wait_reply();
                }
            }
            return Err(ZeroCheckCommitStop::Aborted);
        }
        let reservation = self.reservation.take().expect("reservation held");
        let proposal = self.proposal.expect("proposal held");
        let auth = self.auth.expect("auth held");
        if !self.push_cmd(PersistCmd::VerifyAuthority {
            action_id: self.job.action_id,
            reservation,
            proposal,
            auth,
            base_revision: self.job.base_revision,
            code_buf: String::with_capacity(64),
            msg_buf: String::with_capacity(160),
        }) {
            return Err(ZeroCheckCommitStop::WorkerDisconnected);
        }
        match self.wait_reply() {
            Some(PersistReply::Verified { reservation: Some(r), .. }) => {
                self.reservation = Some(r);
                Ok(())
            }
            Some(_) => {
                drop(self.new_policy.take());
                drop(self.new_jaw.take());
                Err(ZeroCheckCommitStop::Aborted)
            }
            None => {
                drop(self.new_policy.take());
                drop(self.new_jaw.take());
                Err(ZeroCheckCommitStop::WorkerDisconnected)
            }
        }
    }

    async fn mark_persisted(&mut self) -> Result<(), Self::Err> {
        use super::requests::config::ZeroCheckCommitStop;
        let reservation = self.reservation.take().expect("reservation held");
        if !self.push_cmd(PersistCmd::Persisted {
            action_id: self.job.action_id,
            reservation,
            code_buf: String::with_capacity(64),
            msg_buf: String::with_capacity(160),
        }) {
            return Err(ZeroCheckCommitStop::WorkerDisconnected);
        }
        match self.wait_reply() {
            Some(PersistReply::Persisted { reservation: Some(r), .. }) => {
                self.reservation = Some(r);
                Ok(())
            }
            Some(_) => {
                drop(self.new_policy.take());
                drop(self.new_jaw.take());
                Err(ZeroCheckCommitStop::Aborted)
            }
            None => {
                drop(self.new_policy.take());
                drop(self.new_jaw.take());
                Err(ZeroCheckCommitStop::WorkerDisconnected)
            }
        }
    }

    async fn reconcile_after_dir_sync_failure(
        &mut self,
        _target_path: std::path::PathBuf,
        warn: String,
    ) -> Self::Err {
        use super::requests::config::ZeroCheckCommitStop;
        // Staging dir-fsync failed before activation while the official file is untouched:
        // unlink `.pending` and release the GripperCalibration hold (`Cleared`) without leaving
        // a `Reconciling` hold or background retry loop.
        self.discard_pending();
        if let Some(reservation) = self.reservation.take() {
            let unused_policy = self.new_policy.take();
            let unused_jaw = self.new_jaw.take();
            let _ = self.push_cmd(PersistCmd::DirSyncFailed {
                action_id: self.job.action_id,
                reservation,
                warning: warn,
                unused_policy,
                unused_jaw,
                msg_buf: String::with_capacity(160),
            });
            if !self.hooks.leave_final_reply_queued {
                let _ = self.wait_reply();
            }
        }
        ZeroCheckCommitStop::Aborted
    }

    fn after_rename_before_activate(&mut self) -> bool {
        self.hooks
            .after_rename_before_activate
            .as_ref()
            .is_some_and(|h| h())
    }

    async fn activate_and_publish(&mut self, _disk_published: bool) -> Result<Self::Ok, Self::Err> {
        let operator_revoked = !self.op_auth_ok();
        let reservation = self.reservation.take().expect("reservation held");
        let proposal = self.proposal.expect("proposal held");
        let auth = self.auth.expect("auth held");
        let new_policy = self.new_policy.take().expect("new_policy held");
        let new_jaw = self.new_jaw.take();
        let pub_policy = new_policy.clone();
        let pub_jaw = new_jaw.clone();
        if !self.push_cmd(PersistCmd::Activate {
            action_id: self.job.action_id,
            reservation,
            proposal,
            auth,
            base_revision: self.job.base_revision,
            offset_rad: self.job.offset_rad,
            new_policy,
            new_jaw,
            operator_revoked,
            code_buf: String::with_capacity(64),
            msg_buf: String::with_capacity(160),
        }) {
            return Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected);
        }
        let Some(reply) = self.wait_reply() else {
            return Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected);
        };
        if matches!(reply, PersistReply::Activated { .. }) {
            self.activated = true;
            if self.hooks.after_activate_before_publish.as_ref().is_some_and(|h| h()) {
                return Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected);
            }
        }
        let activated = if let PersistReply::Activated { activated_revision, .. } = reply {
            let prep_pol = pub_policy.clone();
            self.published_config.apply_zero_check_commit(
                self.job.offset_rad,
                pub_policy,
                pub_jaw,
                activated_revision,
            );
            if let Some(cur) = self.hub.prep_env() {
                let mut next = (*cur).clone();
                next.config.gripper_policy = Some(prep_pol);
                next.gripper_calib_revision = activated_revision;
                self.hub.update_prep_env(Arc::new(next));
            }
            true
        } else {
            false
        };
        if activated {
            // Rename after the published config is current (no stale window).
            if matches!(
                self.publish_pending(true),
                PublishPendingResult::WorkerDisconnected
            ) {
                return Err(super::requests::config::ZeroCheckCommitStop::WorkerDisconnected);
            }
        }
        Ok(())
    }

    async fn release_pre_rename(&mut self) {
        // Owner already released the reservation inside VerifyAuthority / Abort if taken.
        drop(self.new_policy.take());
        drop(self.new_jaw.take());
    }

    async fn abort_pre_rename_fs(&mut self, phase: &'static str, err: String) -> Self::Err {
        use super::requests::config::ZeroCheckCommitStop;
        if let Some(reservation) = self.reservation.take() {
            let unused_policy = self.new_policy.take();
            let unused_jaw = self.new_jaw.take();
            let _ = self.push_cmd(PersistCmd::Abort {
                action_id: self.job.action_id,
                reservation,
                code: "PERSIST_FAILED".into(),
                message: format!("Failed to {phase} gripper calibration: {err}"),
                unused_policy,
                unused_jaw,
            });
            if !self.hooks.leave_final_reply_queued {
                let _ = self.wait_reply();
            }
        }
        ZeroCheckCommitStop::Aborted
    }

    async fn reconcile_rename_join_error(&mut self, _err: String) -> Self::Err {
        super::requests::config::ZeroCheckCommitStop::Aborted
    }

    fn worker_disconnected_err(&mut self) -> Self::Err {
        super::requests::config::ZeroCheckCommitStop::WorkerDisconnected
    }
}
