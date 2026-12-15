//! The Compliance suite against the simulator: a reference sensor must pass,
//! a legacy (ed1-style) sensor must fail the known TI-style gaps.

use dali_core::compliance::{self, Options, Status};
use dali_core::dongle::Dongle;
use dali_core::ops::Ctx;
use dali_core::sim::Sim;
use dali_core::{ConnState, DongleEvent};
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

fn start(sim: Sim) -> (Dongle, crossbeam_channel::Receiver<DongleEvent>) {
    let (d, rx) = Dongle::start_with_sim(sim);
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        if matches!(d.state(), ConnState::Connected { .. }) {
            return (d, rx);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    panic!("simulator never connected");
}

fn run(sim: Sim, opts: Options) -> compliance::Report {
    let (d, _rx) = start(sim);
    let cancel = AtomicBool::new(false);
    let ctx = Ctx {
        bus: &d,
        cancel: &cancel,
        progress: &|_| {},
    };
    let rep = compliance::run(&ctx, &opts, &|_| {}).unwrap();
    d.shutdown();
    rep
}

#[test]
fn catalog_lists_every_test_once() {
    let c = compliance::catalog();
    assert!(c.len() > 60, "{}", c.len());
    let mut ids: Vec<_> = c.iter().map(|e| e.id.clone()).collect();
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), c.len(), "duplicate test ids");
}

#[test]
fn nist_helpers_behave() {
    // Alternating-ish pseudo random data passes; all-ones fails.
    let mut x = 0x1234_5678_9ABC_DEF1u64;
    let good: Vec<u32> = (0..400)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x & 0xFF_FFFF) as u32
        })
        .collect();
    let (f, b, r) = compliance::nist_p_values(&good);
    assert!(f > 0.01 && b > 0.01 && r > 0.01, "{f} {b} {r}");
    let (f, _, _) = compliance::nist_p_values(&vec![0xFF_FFFF; 400]);
    assert!(f < 0.01);
}

#[test]
fn reference_sensor_passes() {
    let rep = run(
        Sim::reference(Some(5), false),
        Options {
            address: 5,
            isolated_bus: true,
            include_slow: true,
            random_samples: 100,
            ..Default::default()
        },
    );
    let bad: Vec<_> = rep
        .results
        .iter()
        .filter(|r| r.status == Status::Fail)
        .map(|r| format!("{}: {}", r.id, r.detail))
        .collect();
    assert!(bad.is_empty(), "{bad:#?}");
    assert_eq!(rep.random_values.len(), 100);
    assert!(rep.summary.pass > 40, "{:?}", rep.summary);
}

#[test]
fn legacy_sensor_fails_known_gaps() {
    let rep = run(
        Sim::demo(),
        Options {
            address: 0,
            ..Default::default()
        },
    );
    let st = |id: &str| rep.results.iter().find(|r| r.id == id).map(|r| r.status);
    assert_eq!(st("ID-02"), Some(Status::Fail), "version 0x08");
    assert_eq!(st("B0-01"), Some(Status::Fail), "bank 0 layout");
    assert_eq!(st("RS-03"), Some(Status::Fail), "no QUERY RESET STATE");
    assert!(rep.summary.fail >= 4);
}

#[test]
fn only_runs_the_selected_tests() {
    let rep = run(
        Sim::reference(Some(5), false),
        Options {
            address: 5,
            isolated_bus: true,
            only: "rs-0, EV".into(),
            ..Default::default()
        },
    );
    assert!(!rep.results.is_empty());
    assert!(
        rep.results
            .iter()
            .all(|r| r.id.starts_with("RS-0") || r.id.starts_with("EV")),
        "{:?}",
        rep.results.iter().map(|r| &r.id).collect::<Vec<_>>()
    );
    // No QCS target set: the event tests skip, the RS tests pass.
    assert!(rep
        .results
        .iter()
        .filter(|r| r.id.starts_with("RS-0"))
        .all(|r| r.status == Status::Pass));
    assert!(rep
        .results
        .iter()
        .filter(|r| r.id.starts_with("EV"))
        .all(|r| r.status == Status::Skip));
}

#[test]
fn cancel_stops_the_run_promptly() {
    // Cancel at several points of the run: after Cancel, no further test may
    // start, and the run must end within a couple of seconds.
    for at in [1u64, 5, 12, 25] {
        let (d, _rx) = start(Sim::reference(Some(5), false));
        let cancel = AtomicBool::new(false);
        let ctx = Ctx {
            bus: &d,
            cancel: &cancel,
            progress: &|_| {},
        };
        let opts = Options {
            address: 5,
            isolated_bus: true,
            include_slow: true,
            random_samples: 100,
            ..Default::default()
        };
        let t0 = Instant::now();
        let after = std::sync::Mutex::new(Vec::new());
        let rep = std::thread::scope(|s| {
            s.spawn(|| {
                std::thread::sleep(Duration::from_secs(at));
                cancel.store(true, std::sync::atomic::Ordering::SeqCst);
            });
            compliance::run(&ctx, &opts, &|r| {
                if t0.elapsed() > Duration::from_secs(at) + Duration::from_millis(1500) {
                    after.lock().unwrap().push(r.id.clone());
                }
            })
            .unwrap()
        });
        let took = t0.elapsed();
        d.shutdown();
        assert!(
            rep.cancelled,
            "cancel at {at} s: report not marked cancelled"
        );
        assert!(
            took < Duration::from_secs(at + 3),
            "cancel at {at} s: run ended at {took:?}"
        );
        let after = after.into_inner().unwrap();
        assert!(
            after.is_empty(),
            "cancel at {at} s: results after cancel: {after:?}"
        );
    }
}
