//! Return control from the executor to the legacy writer.

use super::*;

impl ArmSupervisor {
    /// Hands ownership cleanly from `OWNER_EXECUTOR` back to `OWNER_LEGACY` when the driver is
    /// already confirmed physically disarmed. Refuses energized handback without a prepared live
    /// periodic legacy receiver — energized callers must use [`Self::handback_to_legacy_with_live_loop`]
    /// so an energized arm is never left without a periodic writer (DRV-F1 B2).
    pub async fn handback_to_legacy(&self, timeout: Duration) -> Result<(), ArmError> {
        self.handback_to_legacy_inner(timeout, None).await
    }

    /// Starts a live legacy control loop parked on a ready gate, executes energized handback,
    /// and unparks the legacy loop immediately after restoring `self.inner` and publishing
    /// `OWNER_LEGACY` (BEFORE worker cleanup finishes — B2). On handback failure, cancels the
    /// parked thread cleanly so no second writer ever runs.
    pub async fn handback_to_legacy_with_live_loop(
        self: &Arc<Self>,
        timeout: Duration,
        period: Duration,
    ) -> Result<(Arc<AtomicBool>, std::thread::JoinHandle<()>), ArmError> {
        let ready = Arc::new((std::sync::Mutex::new(Option::<bool>::None), std::sync::Condvar::new()));
        let control_stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(crate::rt_core::executor::ExecutorStats::default());
        let sup_bg = Arc::clone(self);
        let ready_bg = Arc::clone(&ready);
        let stop_bg = Arc::clone(&control_stop);
        let stats_bg = Arc::clone(&stats);
        let runtime = tokio::runtime::Handle::current();
        let jh = std::thread::Builder::new()
            .name("armd-control-legacy".into())
            .spawn(move || {
                let (lock, cv) = &*ready_bg;
                let proceed = {
                    let mut g = lock.lock().unwrap_or_else(|e| e.into_inner());
                    while g.is_none() {
                        g = cv.wait(g).unwrap_or_else(|e| e.into_inner());
                    }
                    g.unwrap_or(false)
                };
                if !proceed {
                    return;
                }
                sup_bg.attach_legacy_loop_stats(stats_bg.clone());
                sup_bg.run_legacy_control_loop_blocking(period, stop_bg, stats_bg, runtime, None);
            })
            .map_err(|e| ArmError::Internal(format!("failed to prepare legacy receiver thread: {e}")))?;

        match self
            .handback_to_legacy_inner(timeout, Some((&ready, &control_stop)))
            .await
        {
            Ok(()) => Ok((control_stop, jh)),
            Err(e) => {
                {
                    let (lock, cv) = &*ready;
                    *lock.lock().unwrap_or_else(|e| e.into_inner()) = Some(false);
                    cv.notify_all();
                }
                let _ = jh.join();
                Err(e)
            }
        }
    }

    async fn handback_to_legacy_inner(
        &self,
        timeout: Duration,
        live_receiver: Option<(
            &Arc<(std::sync::Mutex<Option<bool>>, std::sync::Condvar)>,
            &Arc<AtomicBool>,
        )>,
    ) -> Result<(), ArmError> {
        let deadline = Instant::now() + timeout;
        let handle = {
            let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
            match std::mem::replace(&mut *slot, OwnerSlot::Transferring) {
                OwnerSlot::Executor(h) => {
                    let _writer = self.update_safe_hold_routing();
                    self.owner_mode.store(OWNER_TRANSFERRING, Ordering::Release);
                    h
                }
                other => {
                    *slot = other;
                    return Err(ArmError::Rejected {
                        status: 409,
                        code: "OWNER_NOT_EXECUTOR".into(),
                        message: "Handback requires active RT executor ownership".into(),
                    });
                }
            }
        };

        struct HandbackGuard<'a> {
            sup: &'a ArmSupervisor,
            handle: Option<crate::rt_core::executor::RtExecutorHandle>,
        }
        impl Drop for HandbackGuard<'_> {
            fn drop(&mut self) {
                if let Some(h) = self.handle.take() {
                    let mut slot = self.sup.owner.lock().unwrap_or_else(|e| e.into_inner());
                    if matches!(*slot, OwnerSlot::Transferring) {
                        *slot = OwnerSlot::Executor(h);
                        let _writer = self.sup.update_safe_hold_routing();
                        self.sup.owner_mode.store(OWNER_EXECUTOR, Ordering::Release);
                    }
                }
            }
        }
        let mut hb_guard = HandbackGuard {
            sup: self,
            handle: Some(handle.clone()),
        };

        // Acquire the legacy shell write lock BEFORE signaling `armd-control` to stop.
        // If cancelled or timed out here, `HandbackGuard` restores `OWNER_EXECUTOR` cleanly.
        let rem = deadline.saturating_duration_since(Instant::now());
        if rem.is_zero() {
            return Err(ArmError::Rejected {
                status: 503,
                code: "HANDBACK_TIMED_OUT".into(),
                message: "Handback deadline expired before acquiring legacy shell".into(),
            });
        }
        let mut guard = match tokio::time::timeout(rem, self.inner.write()).await {
            Ok(g) => g,
            Err(_) => {
                return Err(ArmError::Rejected {
                    status: 503,
                    code: "HANDBACK_TIMED_OUT".into(),
                    message: "Handback timed out waiting for legacy shell lock".into(),
                });
            }
        };

        // Reject bare energized handback without a prepared live receiver BEFORE signaling stop (B2).
        if live_receiver.is_none() && !handle.shutdown_ready().unwrap_or(false) {
            return Err(ArmError::Rejected {
                status: 409,
                code: "HANDBACK_REQUIRES_LIVE_RECEIVER".into(),
                message: "Energized handback requires a prepared live legacy receiver (use handback_to_legacy_with_live_loop)".into(),
            });
        }

        // Zero `.await` points below: commit handback request on `armd-control` within the SAME
        // deadline, carrying `live_receiver.is_some()` to the owner-side commit point (DRV-F1 B4).
        match handle.take_handback_core_until(deadline, live_receiver.is_some()) {
            Ok(mut core) => {
                core.detached = false;
                core.rt_executor_owned = false;
                core.advance_owner_generation();
                core.internal_fault_lane = Arc::clone(&self.internal_fault_lane);
                if let Some(slot) = core.driver.take() {
                    core.driver = Some(slot.into_legacy(Arc::clone(&self.driver_lock_attempts)));
                }
                #[cfg(not(target_arch = "wasm32"))]
                {
                    if let Some(stops) = core.stop_requests.take() {
                        core.sync_stop_generation(stops.applied());
                    }
                    core.reset_consumed_broker_stamps();
                    let ts = crate::rt_core::ops::CoreOps::now_timestamp(&*core);
                    let _ = core.publish_at(ts, self.inner.generation(), false);
                    self.finalize_handback_shadow_on_receiver(&mut core);
                }
                *guard = *core;
                guard.refresh_schema_cache();
                guard.hover_jobs = self
                    .executor_hover_jobs
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .clone();
                let _ = self.drain_pending_disconnects_under_guard(&mut guard, None);
                guard.purge_closed_live_connections();
                *self.sinks.lock().unwrap_or_else(|e| e.into_inner()) = None;
                {
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let mut w = self.update_safe_hold_routing();
                    *slot = OwnerSlot::Legacy;
                    self.owner_mode.store(OWNER_LEGACY, Ordering::Release);
                    *w = WriterEndpoint::Legacy {
                        control_stop: live_receiver.map(|(_, stop)| Arc::clone(stop)),
                        safe_hold: Arc::clone(&self.legacy_safe_hold),
                    };
                }
                hb_guard.handle = None;
                drop(guard);
                // Release the pre-spawned live legacy receiver IMMEDIATELY after dropping `guard`
                // and BEFORE running bounded worker teardown so energized holds continue with
                // minimal inter-frame gap (B2).
                if let Some((ready, _)) = live_receiver {
                    let (lock, cv) = &**ready;
                    *lock.lock().unwrap_or_else(|e| e.into_inner()) = Some(true);
                    cv.notify_all();
                }
                handle.finish_handback_cleanup_until(deadline);
                self.try_drain_pending_disconnects_legacy();
                Ok(())
            }
            Err(crate::rt_core::executor::HandbackFailure::TimedOutSafeHold) => {
                self.published_config.set_available(false);
                {
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let mut w = self.update_safe_hold_routing();
                    *slot = OwnerSlot::Failed;
                    self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                    *w = WriterEndpoint::DetachedSafeHold {
                        safe_hold: handle.safe_hold_control(),
                        control_stop: Arc::new(AtomicBool::new(true)),
                    };
                }
                hb_guard.handle = None;
                drop(guard);
                Err(ArmError::Rejected {
                    status: 503,
                    code: "HANDBACK_STALLED_SAFE_HOLD".into(),
                    message: "Energized handback timed out; exclusive driver retained in SAFE-HOLD"
                        .into(),
                })
            }
            Err(crate::rt_core::executor::HandbackFailure::ExecutorExited) => {
                self.published_config.set_available(false);
                {
                    let mut slot = self.owner.lock().unwrap_or_else(|e| e.into_inner());
                    let _writer = self.update_safe_hold_routing();
                    *slot = OwnerSlot::Failed;
                    self.owner_mode.store(OWNER_FAILED, Ordering::Release);
                }
                hb_guard.handle = None;
                drop(guard);
                Err(ArmError::Rejected {
                    status: 503,
                    code: "EXECUTOR_STOPPED".into(),
                    message: "RT executor exited before handback completed".into(),
                })
            }
        }
    }

    /// Receiver-side shadow handback sequence (N2 + M5): finish any paused incremental insertion,
    /// drain any retained driver staging into the shadow FIFO, flush all pending steps under the
    /// outgoing owner, and switch shadow ownership to `Legacy`.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn finalize_handback_shadow_on_receiver(&self, core: &mut SupervisorInner) {
        core.torque_shadow.finish_pending_insertion();
        if let Some(slot) = core.driver.as_mut() {
            let shadow_rt = &mut core.torque_shadow;
            let _ = slot.with_mut(|drv| {
                while drv.shadow().has_staged_shadow_work() {
                    let before = drv.shadow().staged_shadow_len();
                    shadow_rt.drain_from_driver(drv);
                    if !drv.shadow().has_staged_shadow_work()
                        || drv.shadow().staged_shadow_len() >= before
                    {
                        break;
                    }
                }
            });
        }
        core.flush_torque_shadow();
        core.torque_shadow
            .set_owner(crate::torque::shadow::ShadowOwner::Legacy);
        self.torque_shadow.wake();
    }

    #[cfg(all(not(target_arch = "wasm32"), any(test, feature = "testing")))]
    #[doc(hidden)]
    pub fn test_finalize_handback_shadow_on_receiver(&self, core: &mut SupervisorInner) {
        self.finalize_handback_shadow_on_receiver(core);
    }
}

#[cfg(all(not(target_arch = "wasm32"), any(test, feature = "testing")))]
impl SupervisorInner {
    #[doc(hidden)]
    pub fn test_torque_shadow_mut(&mut self) -> &mut crate::torque::shadow::ShadowRuntime {
        &mut self.torque_shadow
    }

    #[doc(hidden)]
    pub fn test_with_driver_mut(&mut self, f: impl FnOnce(&mut dyn crate::driver::ArmDriver)) {
        if let Some(slot) = self.driver.as_mut() {
            let _ = slot.with_mut(f);
        }
    }
}
