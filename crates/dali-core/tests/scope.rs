//! Scope analysis on synthetic DALI waveforms, and the scope rows of the
//! Compliance suite through the mock scope.

use dali_core::compliance::{self, Options, Status};
use dali_core::dongle::Dongle;
use dali_core::ops::Ctx;
use dali_core::scope::{analyse, parse_num, synth, Synth};
use dali_core::sim::Sim;
use dali_core::ConnState;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

#[test]
fn parses_scope_numbers() {
    assert_eq!(parse_num("C1:VDIV 5.00E+00V"), Some(5.0));
    assert!((parse_num("TDIV 5.00E-03S").unwrap() - 0.005).abs() < 1e-12);
    assert_eq!(parse_num("SARA 2.00E+08Sa/s"), Some(2.0e8));
    assert_eq!(parse_num("1.00GSa/s"), Some(1.0e9));
    assert!((parse_num("500mV").unwrap() - 0.5).abs() < 1e-12);
}

fn one(te: f64, rise: f64) -> dali_core::scope::Analysis {
    one_with(te, rise, 0.0, 0x5A)
}

fn one_with(te: f64, rise: f64, stretch: f64, answer: u32) -> dali_core::scope::Analysis {
    let w = synth(&Synth {
        fs: 20e6,
        window_s: 0.07,
        trigger_at_s: 0.035,
        high: 16.0,
        low: 0.5,
        te_us: te,
        rise_us: rise,
        frames: vec![
            (0.035, 24, 0xA5FE36),
            (0.035 + 27.0 * 2.0 * 416.7e-6 + 9.0 * 416.7e-6, 8, answer),
        ],
        low_stretch_us: stretch,
    });
    analyse(&w).unwrap()
}

#[test]
fn decodes_frames_and_timing() {
    let a = one(416.7, 9.0);
    assert!(
        (a.high - 16.0).abs() < 0.3 && (a.low - 0.5).abs() < 0.3,
        "{} {}",
        a.high,
        a.low
    );
    assert_eq!(a.frames.len(), 2);
    assert_eq!((a.frames[0].bits, a.frames[0].value), (24, 0xA5FE36));
    assert_eq!((a.frames[1].bits, a.frames[1].value), (8, 0x5A));
    for f in &a.frames {
        assert!((f.te_us - 416.7).abs() < 3.0, "te {}", f.te_us);
        assert!(
            f.short_us.0 > 405.0 && f.short_us.1 < 428.0,
            "{:?}",
            f.short_us
        );
        assert!(
            f.long_us.0 > 810.0 && f.long_us.1 < 856.0,
            "{:?}",
            f.long_us
        );
    }
    let rise: f64 = a.frames[1].rise_us.iter().sum::<f64>() / a.frames[1].rise_us.len() as f64;
    assert!((rise - 9.0).abs() < 2.5, "rise {rise}");
    let gap = (a.frames[1].t_start - a.frames[0].t_end) / (a.frames[0].te_us * 1e-6);
    assert!((gap - 9.0).abs() < 0.3, "gap {gap}");
}

/// Bench case (SC-07): the sensor's answer 0x04 decoded as 0x05 because
/// fixed-clock sampling drifted into the stop bits. Asymmetric halves
/// (low longer than high) must still decode on every bit.
#[test]
fn decodes_asymmetric_halves() {
    for stretch in [-20.0, -10.0, 10.0, 14.0, 20.0] {
        for answer in [0x04, 0x24, 0x44, 0x00, 0xFF, 0x5A, 0x01, 0x80] {
            let a = one_with(410.0, 12.0, stretch, answer);
            assert_eq!(a.frames.len(), 2, "stretch {stretch} answer {answer:#x}");
            assert_eq!(
                (a.frames[0].bits, a.frames[0].value),
                (24, 0xA5FE36),
                "stretch {stretch}"
            );
            assert_eq!(
                (a.frames[1].bits, a.frames[1].value),
                (8, answer),
                "stretch {stretch} answer {answer:#x}"
            );
        }
    }
}

/// 101 times edges at 8.0 V; tLOW / tHIGH are reported separately.
#[test]
fn reports_low_and_high_halves_at_8v() {
    let a = one_with(416.7, 12.0, 14.0, 0x04);
    assert!((a.timing_level - 8.0).abs() < 1e-3, "{}", a.timing_level);
    let f = &a.frames[1];
    assert!(
        f.low_us.0 > 420.0 && f.high_us.1 < 413.0,
        "low {:?} high {:?}",
        f.low_us,
        f.high_us
    );
}

#[test]
fn flat_line_is_reported() {
    let w = synth(&Synth {
        fs: 20e6,
        window_s: 0.07,
        trigger_at_s: 0.035,
        high: 16.0,
        low: 0.0,
        te_us: 416.7,
        rise_us: 9.0,
        frames: vec![],
        low_stretch_us: 0.0,
    });
    assert!(analyse(&w).unwrap_err().contains("no DALI activity"));
}

fn run_with_scope(scope: &str) -> compliance::Report {
    let (d, _rx) = Dongle::start_with_sim(Sim::reference(Some(5), false));
    let end = Instant::now() + Duration::from_secs(5);
    while !matches!(d.state(), ConnState::Connected { .. }) && Instant::now() < end {
        std::thread::sleep(Duration::from_millis(20));
    }
    let cancel = AtomicBool::new(false);
    let ctx = Ctx {
        bus: &d,
        cancel: &cancel,
        progress: &|_| {},
    };
    let rep = compliance::run(
        &ctx,
        &Options {
            address: 5,
            scope: scope.into(),
            ..Default::default()
        },
        &|_| {},
    )
    .unwrap();
    d.shutdown();
    rep
}

#[test]
fn mock_scope_rows() {
    let good = run_with_scope("mock");
    let st = |r: &compliance::Report, id: &str| {
        r.results
            .iter()
            .find(|t| t.id == id)
            .map(|t| (t.status, t.detail.clone()))
            .unwrap()
    };
    for id in [
        "SC-01", "SC-02", "SC-03", "SC-04", "SC-05", "SC-06", "SC-07",
    ] {
        let (s, d) = st(&good, id);
        assert!(matches!(s, Status::Pass | Status::Info), "{id}: {s:?} {d}");
    }
    let bad = run_with_scope("mock-bad");
    for id in ["SC-04", "SC-05", "SC-06"] {
        let (s, d) = st(&bad, id);
        assert_eq!(s, Status::Fail, "{id}: {d}");
    }
    let none = run_with_scope("");
    assert_eq!(st(&none, "SC-02").0, Status::Skip);
}
