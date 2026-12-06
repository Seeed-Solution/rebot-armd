//! Probe-off build tests: verifies `rt-probe` disabled builds report `is_enabled() == false`
//! and all probe macros compile to no-ops that never evaluate argument expressions.

use std::sync::atomic::{AtomicUsize, Ordering};

#[test]
fn probe_off_build_is_disabled_and_macros_are_noop() {
    assert!(!crate::rt_core::probe::is_enabled());

    let evals = AtomicUsize::new(0);
    let _bump = || -> u64 {
        evals.fetch_add(1, Ordering::Relaxed);
        42
    };

    let _sess: () = crate::rt_core::probe::session_enter!();
    let _t0: () = crate::rt_core::probe::phase_start!();
    let _g1: () = crate::rt_core::probe::urgent_tx_guard!(urgent_if, _bump() > 0);
    let _g2: () = crate::rt_core::probe::urgent_tx_guard!(protection);

    crate::rt_core::probe::mark!(begin_release, _bump(), _bump(), _bump(), _bump(), _bump(), _bump(), _bump());
    crate::rt_core::probe::mark!(shadow_release_start, _bump());
    crate::rt_core::probe::mark!(shadow_capture, _bump(), _bump());
    crate::rt_core::probe::mark!(urgent_accepted, Stop);
    crate::rt_core::probe::mark!(transport_tx_ok);
    crate::rt_core::probe::mark!(slot_enter, _bump(), false, false, false, false, 0, false, false, false);
    crate::rt_core::probe::mark!(slot_done, _bump(), false);
    crate::rt_core::probe::mark!(finish_release, _bump(), _bump(), _bump(), _bump());

    assert_eq!(
        evals.load(Ordering::Relaxed),
        0,
        "probe-off macros must compile to nothing and evaluate zero arguments"
    );
}
