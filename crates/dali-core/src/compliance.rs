//! Compliance checks for a DALI-2 *input device* (IEC 62386-103 ed2 with
//! 62386-303 occupancy-sensor instances, incl. Amendment 1).
//!
//! This is a bench pre-check, **not** a certification: DiiA certification needs
//! ProbitLab2 / ProbitBench. Everything that is visible at the protocol level
//! through the Lunatone interface is automated here. Electrical and timing
//! tests (62386-101 clause 8, rise/fall times, bit timing, start-up time) and
//! anything needing a power cycle are listed as `Manual` rows so the table also
//! works as a checklist.
//!
//! Test expectations come from the 62386-103 / -303 variable tables and from the
//! DiiA 103 test procedure (memory bank 0 checks, reserved command ranges,
//! frame-size violations, reset values, randomisation). Clause references are
//! indicative.
//!
//! The suite is declared once in [`suite`]; [`catalog`] runs it in "dry" mode to
//! list every test (so the UI can show them as *Not run*), [`run`] executes it.

use crate::dongle::{DongleError, Result};
use crate::ops::{dev, Ctx, DaliBus, Progress};
use crate::scope::{self, Analysis, Instrument};
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, sleep};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Pass,
    Fail,
    /// Deviates from the standard's default/recommendation or could not be judged.
    Warn,
    /// Not run (needs an option such as "isolated bus").
    Skip,
    /// Cannot be tested through the interface; do it on the bench.
    Manual,
    Info,
}

#[derive(Debug, Clone, Serialize)]
pub struct TestResult {
    pub id: String,
    pub group: String,
    pub name: String,
    pub clause: String,
    pub status: Status,
    pub detail: String,
    pub duration_ms: u64,
}

#[derive(Debug, Clone, Serialize)]
pub struct CatalogEntry {
    pub id: String,
    pub group: String,
    pub name: String,
    pub clause: String,
    pub manual: bool,
    /// Needs the "isolated bus" confirmation (affects other devices on the bus).
    pub needs_isolated: bool,
    /// Long-running; only with "include slow tests".
    pub slow: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(default)]
pub struct Options {
    /// Short address (0–63) of the device under test, or 0xFD for a factory-new
    /// (unaddressed) device — the latter needs an isolated bus.
    pub address: u8,
    /// The device is factory new / was just erased: also check factory defaults.
    pub factory_new: bool,
    /// Only the device under test is on this DALI bus (no luminaires, no other sensors).
    pub isolated_bus: bool,
    /// Also run the slow tests (full randomisation sample, full reserved-command sweep).
    pub include_slow: bool,
    /// RANDOMISE samples for the randomisation test (DiiA uses 400).
    pub random_samples: u32,
    /// Oscilloscope address (Siglent SDS1000X-E SCPI, `host[:port]`; `mock` for a
    /// simulated scope). Empty = no scope measurements.
    pub scope: String,
    /// SSH target of the QCS companion (`user@host`), used to trigger occupancy
    /// through `test_link` for the event tests. Empty = event tests skipped.
    /// Needs key-based SSH (no password prompt) and emsensord stopped.
    pub qcs: String,
    /// Path of the QCS bench harness on the QCS.
    pub test_link: String,
    /// Run the power-cycle test at the end (prompts to unplug and replug the
    /// device).
    pub power_cycle: bool,
    /// Run only these tests: comma-separated ID prefixes such as "EV" or
    /// "EV-03, PC" (case ignored). Empty = the whole suite.
    pub only: String,
}

impl Options {
    /// Whether test `id` is part of this run (see [`Options::only`]).
    pub fn selects(&self, id: &str) -> bool {
        let mut any = false;
        for p in self
            .only
            .split(',')
            .map(str::trim)
            .filter(|p| !p.is_empty())
        {
            any = true;
            if id.to_ascii_uppercase().starts_with(&p.to_ascii_uppercase()) {
                return true;
            }
        }
        !any
    }
}

impl Default for Options {
    fn default() -> Self {
        Self {
            address: 0,
            factory_new: false,
            isolated_bus: false,
            include_slow: false,
            random_samples: 400,
            scope: String::new(),
            qcs: String::new(),
            test_link: "./qcs-bench/test_link".into(),
            power_cycle: false,
            only: String::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct Summary {
    pub pass: u32,
    pub fail: u32,
    pub warn: u32,
    pub skip: u32,
    pub manual: u32,
    pub info: u32,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    pub address: u8,
    pub results: Vec<TestResult>,
    pub summary: Summary,
    /// randomAddress values collected by the randomisation test (24-bit each).
    pub random_values: Vec<u32>,
    pub cancelled: bool,
}

// ---------------------------------------------------------------------------
// Test plumbing
// ---------------------------------------------------------------------------

type Out = (Status, String);

fn pass(s: impl Into<String>) -> Result<Out> {
    Ok((Status::Pass, s.into()))
}
fn fail(s: impl Into<String>) -> Result<Out> {
    Ok((Status::Fail, s.into()))
}
fn warn(s: impl Into<String>) -> Result<Out> {
    Ok((Status::Warn, s.into()))
}
fn info(s: impl Into<String>) -> Result<Out> {
    Ok((Status::Info, s.into()))
}
fn skip(s: impl Into<String>) -> Result<Out> {
    Ok((Status::Skip, s.into()))
}
fn verdict(ok: bool, good: impl Into<String>, bad: impl Into<String>) -> Result<Out> {
    if ok {
        pass(good)
    } else {
        fail(bad)
    }
}

#[derive(Clone, Copy)]
struct Meta {
    id: &'static str,
    group: &'static str,
    name: &'static str,
    clause: &'static str,
    isolated: bool,
    slow: bool,
}

const fn m(
    id: &'static str,
    group: &'static str,
    name: &'static str,
    clause: &'static str,
) -> Meta {
    Meta {
        id,
        group,
        name,
        clause,
        isolated: false,
        slow: false,
    }
}
impl Meta {
    const fn iso(mut self) -> Self {
        self.isolated = true;
        self
    }
    const fn slow(mut self) -> Self {
        self.slow = true;
        self
    }
}

/// Everything a running test needs.
struct Env<'a> {
    ctx: &'a Ctx<'a>,
    o: &'a Options,
    bank0: Option<Vec<Option<u8>>>,
    random_values: Vec<u32>,
    cancelled: bool,
    scope: Option<Box<dyn Instrument>>,
    scope_err: Option<String>,
    captures: Vec<Capture>,
    /// Asks the operator to do something; false = skip / cancel.
    prompt: &'a dyn Fn(&str) -> bool,
    /// Result of the QCS link check (EV-01).
    qcs_ok: Option<bool>,
    /// Result of the power cycle (PC-01), used by PC-02..PC-04.
    pc: Option<PowerCycle>,
}

/// A frame another bus master (the device under test) put on the bus.
#[derive(Clone, Copy, Debug)]
struct BusFrame {
    /// ms, from the interface's bus clock when it has one, else host time.
    t_ms: f64,
    value: u32,
}

struct PowerCycle {
    /// Power notification frames after the device came back.
    notifications: Vec<BusFrame>,
    /// ms from the first answer after power-up to each notification.
    notif_after_answer_ms: Vec<f64>,
    /// ms from "bus voltage present" to the first answer, when the interface
    /// reported the voltage returning.
    startup_ms: Option<f64>,
}

struct Capture {
    forward: u32,
    answer: Option<u8>,
    a: Analysis,
}

const DEVICE: u8 = dev::DEVICE;

fn ev_suite(r: &mut Runner) {
    // Every test starts from RESET (filter 0x03, scheme 0, priority 4,
    // tDeadtime 2, tReport 20) with the sensor vacant.
    r.t(m("EV-01", G_EV, "QCS link: SSH, test_link, emsensord stopped", "bench setup"), |e| {
        if e.o.qcs.trim().is_empty() {
            return skip("Set the QCS SSH target to run the event tests.");
        }
        if e.bus().records().is_none() {
            e.qcs_ok = Some(false);
            return skip("Needs the interface's bus monitor (not available on this bus).");
        }
        let svc = match qcs_shell(&e.o.qcs, "systemctl is-active emsensord", e.ctx.cancel) {
            Ok(t) => t.trim().to_string(),
            Err(err) => {
                e.qcs_ok = Some(false);
                return fail(format!("{err}. Set up key-based SSH (ssh-copy-id {}).", e.o.qcs));
            }
        };
        if svc == "active" {
            e.qcs_ok = Some(false);
            return fail("emsensord is running and holds the serial port. Stop it first (systemctl stop emsensord).");
        }
        match qcs_triggers(e.o, &['4', '2'], e.ctx.cancel) {
            Ok(2) => {
                e.qcs_ok = Some(true);
                pass(format!("{} reachable, emsensord {svc}, test_link acknowledged 2 triggers", e.o.qcs))
            }
            Ok(n) => {
                e.qcs_ok = Some(false);
                fail(format!("test_link: {n} of 2 triggers acknowledged"))
            }
            Err(err) => {
                e.qcs_ok = Some(false);
                fail(format!("test_link: {err}"))
            }
        }
    });
    r.t(
        m(
            "EV-02",
            G_EV,
            "Occupied and vacant events (default filter), instance addressing, presence sensor",
            "303 Table 2, Table 3; 103 Table 3",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            let a = match e.ev_trigger(&rx, &['1'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            let b = match e.ev_trigger(&rx, &['2'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            let ok = a.len() == 1
                && a[0].value == ev_scheme0(0x02)
                && b.len() == 1
                && b[0].value == ev_scheme0(0x00);
            verdict(
                ok,
                "occupied 0x868002, vacant 0x868000",
                format!(
                    "occupied: {} (expected 0x868002); vacant: {} (expected 0x868000)",
                    frames_str(&a),
                    frames_str(&b)
                ),
            )
        },
    );
    r.t(
        m(
            "EV-03",
            G_EV,
            "Movement and no-movement events are off by default",
            "303 Table 3 (filter default 0x03)",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            if let Err(x) = e.ev_trigger(&rx, &['1'], 800) {
                return fail(x);
            }
            let v = match e.ev_trigger(&rx, &['3', '4'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            verdict(
                v.is_empty(),
                "no event for movement / no movement",
                format!("sent {}", frames_str(&v)),
            )
        },
    );
    r.t(
        m(
            "EV-04",
            G_EV,
            "Movement events when enabled in the filter",
            "303 Table 2, Table 3",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            e.dtr(0, 0x1B)?;
            e.cfg(0, 0x68)?;
            if let Err(x) = e.ev_trigger(&rx, &['1'], 800) {
                return fail(x);
            }
            let a = match e.ev_trigger(&rx, &['3'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            let b = match e.ev_trigger(&rx, &['4'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            e.reset()?;
            let ok = a.len() == 1
                && a[0].value == ev_scheme0(0x03)
                && b.len() == 1
                && b[0].value == ev_scheme0(0x02);
            verdict(
                ok,
                "movement 0x868003, no movement 0x868002",
                format!(
                    "movement: {} (expected 0x868003); no movement: {} (expected 0x868002)",
                    frames_str(&a),
                    frames_str(&b)
                ),
            )
        },
    );
    r.t(m("EV-05", G_EV, "CATCH MOVEMENT reports one movement event, then clears catching", "303 9.4.6; 0x20 / 0x2F"), |e| {
        let rx = match e.ev_setup()? { Ok(rx) => rx, Err(o) => return Ok(o) };
        if let Err(x) = e.ev_trigger(&rx, &['1'], 800) { return fail(x); }
        e.bus().send(24, dev::cmd(e.addr(), 0, 0x20), false)?;
        let set = e.yes(0, 0x2F)?;
        let a = match e.ev_trigger(&rx, &['3'], 1500) { Ok(v) => v, Err(x) => return fail(x) };
        let cleared = !e.yes(0, 0x2F)?;
        let b = match e.ev_trigger(&rx, &['4', '3'], 1500) { Ok(v) => v, Err(x) => return fail(x) };
        let ok = set && a.len() == 1 && a[0].value == ev_scheme0(0x03) && cleared && b.is_empty();
        verdict(ok, "catching YES, one movement event, catching cleared, next movement silent",
            format!("catching after CATCH: {set}; movement: {}; catching cleared: {cleared}; next movement: {}", frames_str(&a), frames_str(&b)))
    });
    r.t(
        m(
            "EV-06",
            G_EV,
            "No events while the instance is disabled",
            "103 9.10.3",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            e.cfg(0, 0x63)?;
            let v = e.ev_trigger(&rx, &['1', '2'], 1500);
            e.cfg(0, 0x62)?;
            let v = match v {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            verdict(
                v.is_empty(),
                "silent while disabled",
                format!("sent {} while disabled", frames_str(&v)),
            )
        },
    );
    r.t(m("EV-07", G_EV, "No events in quiescent mode", "103 9.10.4"), |e| {
        let rx = match e.ev_setup()? { Ok(rx) => rx, Err(o) => return Ok(o) };
        e.cfg(DEVICE, 0x1D)?;
        let v = e.ev_trigger(&rx, &['1', '2'], 1500);
        e.cfg(DEVICE, 0x1E)?;
        let after = match e.ev_trigger(&rx, &['1'], 1500) { Ok(v) => v, Err(x) => return fail(x) };
        let v = match v { Ok(v) => v, Err(x) => return fail(x) };
        let ok = v.is_empty() && after.len() == 1;
        verdict(ok, "silent in quiescent mode; events again after STOP QUIESCENT MODE (not queued)",
            format!("in quiescent: {}; after STOP: {} (expected one occupied event, nothing queued)", frames_str(&v), frames_str(&after)))
    });
    r.t(
        m(
            "EV-08",
            G_EV,
            "Deadtime: second event waits for tDeadtime and replaces nothing sent",
            "303 9.5.3, 9.4.5",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            e.dtr(0, 20)?;
            e.cfg(0, 0x23)?;
            // Occupied, then within the 1 s deadtime vacant, occupied, vacant: the
            // first goes out at once; the last pending one (vacant) after 1 s.
            let v = match e.ev_trigger(&rx, &['1', '2', '1', '2'], 2500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            e.reset()?;
            if v.len() != 2 || v[0].value != ev_scheme0(0x02) || v[1].value != ev_scheme0(0x00) {
                return fail(format!(
                    "events {} (expected occupied then, after the deadtime, only vacant)",
                    frames_str(&v)
                ));
            }
            let gap = v[1].t_ms - v[0].t_ms;
            verdict(
                (950.0..=1300.0).contains(&gap),
                format!("occupied, then vacant {gap:.0} ms later (tDeadtime 1 s)"),
                format!("gap {gap:.0} ms (expected about 1000 ms)"),
            )
        },
    );
    r.t(
        m(
            "EV-09",
            G_EV,
            "Repeat events: 'still vacant' every tReport when enabled",
            "303 9.4.4, 9.5.2",
        )
        .slow(),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            e.dtr(0, 0x07)?;
            e.cfg(0, 0x68)?;
            e.dtr(0, 2)?;
            e.cfg(0, 0x22)?;
            // An event restarts the report timer with the new tReport.
            let v = match e.ev_trigger(&rx, &['1', '2'], 7000) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            e.reset()?;
            let reps: Vec<BusFrame> = v
                .iter()
                .copied()
                .filter(|f| f.value == ev_scheme0(0x04))
                .collect();
            if reps.len() < 2 {
                return fail(format!(
                    "events {} (expected 'still vacant' 0x868004 every 2 s)",
                    frames_str(&v)
                ));
            }
            let gaps: Vec<f64> = reps.windows(2).map(|w| w[1].t_ms - w[0].t_ms).collect();
            let ok = gaps.iter().all(|g| (1800.0..=2200.0).contains(g));
            verdict(
                ok,
                format!(
                    "{} repeats, {} ms apart",
                    reps.len(),
                    gaps.iter()
                        .map(|g| format!("{g:.0}"))
                        .collect::<Vec<_>>()
                        .join("/")
                ),
                format!(
                    "repeat gaps {:?} ms (expected 2000 ±10 %)",
                    gaps.iter().map(|g| g.round()).collect::<Vec<_>>()
                ),
            )
        },
    );
    r.t(
        m(
            "EV-10",
            G_EV,
            "Device-group addressing uses the lowest group (eventScheme 3)",
            "103 9.7.3, Table 3",
        ),
        |e| {
            let rx = match e.ev_setup()? {
                Ok(rx) => rx,
                Err(o) => return Ok(o),
            };
            // Groups 7 and 9: lowest is 7.
            e.dtr(1, 0x80)?;
            e.dtr(2, 0x02)?;
            e.cfg(DEVICE, 0x19)?;
            e.dtr(0, 3)?;
            e.cfg(0, 0x67)?;
            let v = match e.ev_trigger(&rx, &['1'], 1500) {
                Ok(v) => v,
                Err(x) => return fail(x),
            };
            e.reset()?;
            // 1 0 GGGGG 0 | 0 TTTTT ee | info: group 7, type 3, occupied
            let want = 0x8E_0C02;
            verdict(
                v.len() == 1 && v[0].value == want,
                "0x8E0C02 (group 7, type 3, occupied)",
                format!("sent {} (expected 0x8E0C02)", frames_str(&v)),
            )
        },
    );
}

fn power_cycle_suite(r: &mut Runner) {
    r.t(m("PC-01", G_PC, "Power cycle: device restarts and sends one POWER NOTIFICATION", "103 9.13.2, 9.7.2 Table 7"), |e| {
        if !e.o.power_cycle {
            return skip("Tick 'Power-cycle test' to run (prompts you to unplug and replug the device).");
        }
        let Some(rx) = e.bus().records() else {
            return skip("Needs the interface's bus monitor (not available on this bus).");
        };
        // Settings that must survive (checked in PC-02); group 5, priority 3,
        // instance group 9, filter 0x07, tReport 7; notification enabled.
        e.reset()?;
        e.dtr(0, 3)?;
        e.cfg(0, 0x61)?;
        e.dtr(1, 0x20)?;
        e.dtr(2, 0)?;
        e.cfg(DEVICE, 0x19)?;
        e.dtr(0, 9)?;
        e.cfg(0, 0x64)?;
        e.dtr(0, 0x07)?;
        e.cfg(0, 0x68)?;
        e.dtr(0, 7)?;
        e.cfg(0, 0x22)?;
        e.cfg(DEVICE, 0x1F)?;
        (e.ctx.progress)(Progress {
            phase: "compliance".into(),
            message: "Waiting 30 s so the settings are saved (103 9.18)".into(),
            fraction: 0.99,
        });
        for _ in 0..60 {
            e.stop_check()?;
            e.wait(500)?;
        }
        if !(e.prompt)("Unplug the device's power now. Click Continue once it is off.") {
            e.reset()?;
            return skip("Skipped at the prompt.");
        }
        if e.qdev(0x30)?.is_some() {
            if !(e.prompt)("The device still answers. Make sure it is unplugged, then click Continue.") {
                e.reset()?;
                return skip("Skipped at the prompt.");
            }
            if e.qdev(0x30)?.is_some() {
                e.reset()?;
                return fail("Device still answered after it was meant to be unplugged.");
            }
        }
        if !(e.prompt)("Click Continue, then plug the device back in within 30 s.") {
            return skip("Skipped at the prompt (the device is still unplugged).");
        }
        drain(&rx);
        // Poll until it answers, keeping every record for the analysis.
        let mut recs: Vec<crate::monitor::BusRecord> = vec![];
        let t_start = Instant::now();
        let mut answered = false;
        while t_start.elapsed() < Duration::from_secs(30) {
            e.stop_check()?;
            let ans = e.qdev(0x30).ok().flatten();
            recs.extend(rx.try_iter());
            if ans.is_some() {
                answered = true;
                break;
            }
            e.wait(50)?;
        }
        if !answered {
            return fail("No answer within 30 s of the prompt.");
        }
        // Timestamp of the device's first answer after power-up: the backward
        // frame of the query that just succeeded (all earlier polls got none).
        e.wait(100)?;
        recs.extend(rx.try_iter());
        let t_ans = recs
            .iter()
            .rev()
            .find(|r| r.dir == crate::monitor::Dir::Ans)
            .map(|r| r.host_ms);
        // Keep listening for the notification (sent 1.3-5.0 s after power-on).
        let end = Instant::now() + Duration::from_millis(6000);
        while Instant::now() < end {
            if let Ok(r) = rx.recv_timeout(Duration::from_millis(100)) {
                recs.push(r);
            }
        }
        let volt = recs
            .iter()
            .filter(|r| {
                matches!(r.dir, crate::monitor::Dir::Sys | crate::monitor::Dir::Note)
                    && (r.detail.to_lowercase().contains("bus voltage present")
                        || r.command.to_lowercase().contains("bus voltage present"))
            })
            .map(|r| r.host_ms)
            .last();
        let notifs: Vec<(f64, BusFrame)> = recs
            .iter()
            .filter_map(|r| bus_frame(r).map(|f| (r.host_ms, f)))
            .filter(|(_, f)| f.value & 0xFF_E000 == 0xFE_E000)
            .collect();
        e.pc = Some(PowerCycle {
            notifications: notifs.iter().map(|x| x.1).collect(),
            notif_after_answer_ms: match t_ans {
                Some(t) => notifs.iter().map(|x| x.0 - t).collect(),
                None => vec![],
            },
            startup_ms: match (t_ans, volt) {
                (Some(t), Some(v)) => Some(t - v),
                _ => None,
            },
        });
        // Expected device information: group 5 valid; short address if any.
        let mut want = 0xFE_E000 | (1 << 12) | (5 << 7);
        if e.o.address != 0xFD {
            want |= (1 << 6) | (e.o.address as u32 & 0x3F);
        }
        let pc = e.pc.as_ref().unwrap();
        let times = if pc.notif_after_answer_ms.is_empty() {
            "time not available".to_string()
        } else {
            pc.notif_after_answer_ms.iter().map(|t| format!("{t:.0} ms")).collect::<Vec<_>>().join(", ")
        };
        let ok = pc.notifications.len() == 1 && pc.notifications[0].value == want;
        verdict(ok, format!("one POWER NOTIFICATION 0x{want:06X}, {times} after the first answer"),
            format!("notifications: {} (expected exactly one 0x{want:06X}); times after first answer: {times}", frames_str(&pc.notifications)))
    });
    r.t(m("PC-02", G_PC, "Settings survive the power cycle", "103 9.18; DiiA 12.4.11"), |e| {
        if e.pc.is_none() {
            return skip("Runs after PC-01.");
        }
        let prio = e.qi(0x84)?;
        let groups = e.qdev(0x41)?;
        let ig = e.qi(0x88)?;
        let filt = e.qi(0x90)?;
        let rep = e.qi(0x2E)?;
        let pcn = e.yes(DEVICE, 0x45)?;
        let mut bad = vec![];
        if prio != Some(3) { bad.push(format!("eventPriority {} (set 3)", hx(prio))); }
        if groups.map(|g| g & 0x20 != 0) != Some(true) { bad.push(format!("groups 0-7 {} (group 5 set)", hx(groups))); }
        if ig != Some(9) { bad.push(format!("instance group {} (set 9)", hx(ig))); }
        if filt != Some(0x07) { bad.push(format!("eventFilter {} (set 0x07)", hx(filt))); }
        if rep != Some(7) { bad.push(format!("tReport {} (set 7)", hx(rep))); }
        if !pcn { bad.push("power cycle notification not enabled (set)".into()); }
        verdict(bad.is_empty(), "priority 3, group 5, instance group 9, filter 0x07, tReport 7, notification enabled", bad.join("; "))
    });
    r.t(m("PC-03", G_PC, "powerCycleSeen set after power-up, cleared by RESET POWER CYCLE SEEN", "103 Table 17 bit 5; 0x01"), |e| {
        if e.pc.is_none() {
            return skip("Runs after PC-01.");
        }
        let before = e.qdev(0x30)?;
        e.cfg(DEVICE, 0x01)?;
        let after = e.qdev(0x30)?;
        // Clean up: back to defaults, notification off.
        e.cfg(DEVICE, 0x20)?;
        e.reset()?;
        let ok = before.map(|s| s & 0x20 != 0) == Some(true) && after.map(|s| s & 0x20 == 0) == Some(true);
        verdict(ok, format!("status {} → {}", hx(before), hx(after)), format!("status {} after power-up, {} after RESET POWER CYCLE SEEN (bit 5 expected set, then clear)", hx(before), hx(after)))
    });
    r.t(m("PC-04", G_PC, "Start-up: first answer after the bus voltage returns (≤ 1200 ms, bus powered)", "101 4.11.6 Table 6"), |e| {
        let Some(pc) = e.pc.as_ref() else {
            return skip("Runs after PC-01.");
        };
        match pc.startup_ms {
            Some(ms) => verdict(ms <= 1200.0, format!("{ms:.0} ms"), format!("{ms:.0} ms (limit 1200 ms for a bus-powered device)")),
            None => info("The interface did not report the bus voltage returning, so the start-up time could not be measured (the bus stayed powered)."),
        }
    });
}

// ---------------------------------------------------------------------------
// QCS link (occupancy triggers through test_link) and bus frame capture
// ---------------------------------------------------------------------------

/// Run a shell command on the QCS over SSH (key auth only, never prompts).
/// Gives up after 20 s so a stuck remote command can't hang the run.
fn qcs_shell(target: &str, cmd: &str, cancel: &AtomicBool) -> std::result::Result<String, String> {
    use std::io::Read;
    use std::process::Stdio;
    let mut child = std::process::Command::new("ssh")
        .args([
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "StrictHostKeyChecking=accept-new",
            "--",
            target,
            cmd,
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("could not run ssh: {e}"))?;
    let mut so = child.stdout.take().unwrap();
    let mut se = child.stderr.take().unwrap();
    let ro = thread::spawn(move || {
        let mut v = vec![];
        let _ = so.read_to_end(&mut v);
        String::from_utf8_lossy(&v).into_owned()
    });
    let re = thread::spawn(move || {
        let mut v = vec![];
        let _ = se.read_to_end(&mut v);
        String::from_utf8_lossy(&v).into_owned()
    });
    let t0 = Instant::now();
    let status = loop {
        match child.try_wait() {
            Ok(Some(st)) => break st,
            Ok(None) if cancel.load(Ordering::Relaxed) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err("cancelled".into());
            }
            Ok(None) if t0.elapsed() > Duration::from_secs(20) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("ssh to {target}: no reply within 20 s"));
            }
            Ok(None) => thread::sleep(Duration::from_millis(20)),
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("ssh: {e}"));
            }
        }
    };
    let text = ro.join().unwrap_or_default() + &re.join().unwrap_or_default();
    if status.code() == Some(255) {
        return Err(format!(
            "ssh to {target} failed: {}",
            text.lines().last().unwrap_or("").trim()
        ));
    }
    Ok(text)
}

/// Feed `keys` (one test_link command per line) to test_link on the QCS and
/// return how many triggers the MSPM0 acknowledged.
fn qcs_triggers(
    o: &Options,
    keys: &[char],
    cancel: &AtomicBool,
) -> std::result::Result<usize, String> {
    let input: String = keys.iter().map(|k| format!("{k}\\n")).collect();
    // test_link quits at end of input without waiting for the ACKs, so keep
    // its input open long enough for them (each arrives within about a
    // second), then quit with 'q'.
    let hold = 2 + keys.len();
    let cmd = format!(
        "(printf '{input}'; sleep {hold}; printf 'q\\n') | {}",
        o.test_link
    );
    let out = qcs_shell(&o.qcs, &cmd, cancel)?;
    // test_link's "> " prompt can sit in front of an output line
    // (">    ACK  ..."), so strip it before looking at the line.
    let log: Vec<&str> = out
        .lines()
        .map(|l| l.trim().trim_start_matches('>').trim())
        .filter(|l| l.starts_with("FAIL") || l.starts_with("ACK") || l.starts_with("->"))
        .collect();
    let acks = log.iter().filter(|l| l.starts_with("ACK")).count();
    let fails = log.iter().filter(|l| l.starts_with("FAIL")).count();
    if fails > 0 {
        return Err(format!(
            "{fails} trigger(s) not acknowledged by the MSPM0. test_link: {}",
            log.join(" | ")
        ));
    }
    if acks != keys.len() {
        let last = out.lines().last().unwrap_or("").trim().to_string();
        return Err(format!(
            "test_link acknowledged {acks} of {} trigger(s) (last output: {last})",
            keys.len()
        ));
    }
    Ok(acks)
}

/// 24-bit frames the device under test sent (not ours, not answers) that
/// arrive within `ms`.
fn collect_frames(
    rx: &crossbeam_channel::Receiver<crate::monitor::BusRecord>,
    ms: u64,
) -> Vec<BusFrame> {
    let end = Instant::now() + Duration::from_millis(ms);
    let mut v = vec![];
    loop {
        let left = end.saturating_duration_since(Instant::now());
        if left.is_zero() {
            break;
        }
        match rx.recv_timeout(left) {
            Ok(r) => {
                if let Some(f) = bus_frame(&r) {
                    v.push(f);
                }
            }
            Err(_) => break,
        }
    }
    v
}

fn bus_frame(r: &crate::monitor::BusRecord) -> Option<BusFrame> {
    if r.dir != crate::monitor::Dir::Rx || r.bits != 24 || r.error {
        return None;
    }
    let hex: String = r.raw.chars().filter(|c| c.is_ascii_hexdigit()).collect();
    let value = u32::from_str_radix(&hex, 16).ok()?;
    let t_ms = r.bus_us.map(|us| us as f64 / 1000.0).unwrap_or(r.host_ms);
    Some(BusFrame { t_ms, value })
}

fn drain(rx: &crossbeam_channel::Receiver<crate::monitor::BusRecord>) {
    while rx.try_recv().is_ok() {}
}

/// INPUT NOTIFICATION of instance 0 (type 3) with instance addressing
/// (eventScheme 0, 103 Table 3): 1 0 TTTTT 0 | 1 NNNNN ee | event info.
const fn ev_scheme0(info: u8) -> u32 {
    0x86_8000 | info as u32
}

fn frames_str(v: &[BusFrame]) -> String {
    if v.is_empty() {
        return "none".into();
    }
    v.iter()
        .map(|f| format!("0x{:06X}", f.value))
        .collect::<Vec<_>>()
        .join(", ")
}

impl Env<'_> {
    /// Ready for an event test: QCS configured and reachable, interface
    /// monitor available. Leaves the device RESET and vacant, and returns the
    /// monitor receiver. Err(out) = skip/fail result to report instead.
    fn ev_setup(
        &mut self,
    ) -> Result<std::result::Result<crossbeam_channel::Receiver<crate::monitor::BusRecord>, Out>>
    {
        if self.o.qcs.trim().is_empty() {
            return Ok(Err((
                Status::Skip,
                "Set the QCS SSH target to run the event tests.".into(),
            )));
        }
        if self.qcs_ok == Some(false) {
            return Ok(Err((
                Status::Skip,
                "QCS link not available (see EV-01).".into(),
            )));
        }
        let Some(rx) = self.bus().records() else {
            return Ok(Err((
                Status::Skip,
                "Needs the interface's bus monitor (not available on this bus).".into(),
            )));
        };
        self.reset()?;
        if let Err(e) = qcs_triggers(self.o, &['4', '2'], self.ctx.cancel) {
            return Ok(Err((Status::Fail, format!("QCS: {e}"))));
        }
        self.wait(400)?;
        drain(&rx);
        Ok(Ok(rx))
    }
    /// Send occupancy triggers and collect the device's frames for `ms`.
    fn ev_trigger(
        &self,
        rx: &crossbeam_channel::Receiver<crate::monitor::BusRecord>,
        keys: &[char],
        ms: u64,
    ) -> std::result::Result<Vec<BusFrame>, String> {
        drain(rx);
        qcs_triggers(self.o, keys, self.ctx.cancel)?;
        Ok(collect_frames(rx, ms))
    }
}

impl Env<'_> {
    fn bus(&self) -> &dyn DaliBus {
        self.ctx.bus
    }
    fn addr(&self) -> u8 {
        if self.o.address == 0xFD {
            0xFD
        } else {
            dev::short(self.o.address & 0x3F)
        }
    }
    fn stop_check(&mut self) -> Result<()> {
        if self.ctx.cancel.load(Ordering::Relaxed) {
            self.cancelled = true;
            return Err(DongleError::Other("cancelled".into()));
        }
        Ok(())
    }
    /// Query on instance byte `inst`; None = no answer.
    fn q(&self, inst: u8, op: u8) -> Result<Option<u8>> {
        Ok(self
            .bus()
            .query(24, dev::cmd(self.addr(), inst, op))?
            .value())
    }
    fn qdev(&self, op: u8) -> Result<Option<u8>> {
        self.q(DEVICE, op)
    }
    fn qi(&self, op: u8) -> Result<Option<u8>> {
        self.q(0, op)
    }
    fn yes(&self, inst: u8, op: u8) -> Result<bool> {
        Ok(self.bus().query(24, dev::cmd(self.addr(), inst, op))?.yes())
    }
    /// Configuration command: sent twice.
    fn cfg(&self, inst: u8, op: u8) -> Result<()> {
        self.bus().send(24, dev::cmd(self.addr(), inst, op), true)
    }
    fn dtr(&self, n: u8, v: u8) -> Result<()> {
        self.bus().send(24, dev::special(dev::DTR0 + n, v), false)
    }
    fn sp(&self, instr: u8, d: u8, twice: bool) -> Result<()> {
        self.bus().send(24, dev::special(instr, d), twice)
    }
    fn sp_q(&self, instr: u8, d: u8) -> Result<bool> {
        Ok(self.bus().query(24, dev::special(instr, d))?.yes())
    }
    fn reset_state(&self) -> Result<bool> {
        self.yes(DEVICE, 0x48)
    }
    /// Snapshot of every writable variable we can read back. Used to prove that a
    /// command was ignored even when the device does not implement QUERY RESET STATE.
    fn fingerprint(&self) -> Result<Vec<(&'static str, Option<u8>)>> {
        let mut v = vec![];
        for (n, op) in [
            ("DTR0", 0x36),
            ("DTR1", 0x37),
            ("DTR2", 0x38),
            ("randomAddress H", 0x39),
            ("randomAddress M", 0x3A),
            ("randomAddress L", 0x3B),
            ("operatingMode", 0x3E),
            ("groups 0-7", 0x41),
            ("groups 8-15", 0x42),
            ("groups 16-23", 0x43),
            ("groups 24-31", 0x44),
            ("quiescent", 0x40),
            ("resetState", 0x48),
        ] {
            v.push((n, self.qdev(op)?));
        }
        for (n, op) in [
            ("instance groups", 0x88),
            ("instance group 1", 0x89),
            ("instance group 2", 0x8A),
            ("eventScheme", 0x8B),
            ("eventPriority", 0x84),
            ("eventFilter", 0x90),
            ("instance active", 0x86),
            ("tDeadtime", 0x2C),
            ("tHold", 0x2D),
            ("tReport", 0x2E),
        ] {
            v.push((n, self.qi(op)?));
        }
        Ok(v)
    }
    /// Names of the variables that differ from `base` (None = identical).
    fn diff(&self, base: &[(&'static str, Option<u8>)]) -> Result<Option<String>> {
        let now = self.fingerprint()?;
        let d: Vec<String> = base
            .iter()
            .zip(now.iter())
            .filter(|(a, b)| a.1 != b.1)
            .map(|(a, b)| format!("{} {}→{}", a.0, hx(a.1), hx(b.1)))
            .collect();
        Ok(if d.is_empty() {
            None
        } else {
            Some(d.join(", "))
        })
    }
    fn dtrs(&self) -> Result<[Option<u8>; 3]> {
        Ok([self.qdev(0x36)?, self.qdev(0x37)?, self.qdev(0x38)?])
    }
    /// Sleep `ms`, stopping early (with the "cancelled" error) if the run is
    /// cancelled.
    fn wait(&self, ms: u64) -> Result<()> {
        let end = Instant::now() + Duration::from_millis(ms);
        loop {
            if self.ctx.cancel.load(Ordering::Relaxed) {
                return Err(DongleError::Other("cancelled".into()));
            }
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(());
            }
            sleep(left.min(Duration::from_millis(50)));
        }
    }
    /// RESET (twice) and wait for the device to finish (the standard allows 300 ms).
    fn reset(&self) -> Result<()> {
        self.dtr(0, 0)?;
        self.cfg(DEVICE, 0x10)?;
        self.wait(450)
    }
    fn search(&self, v: u32) -> Result<()> {
        self.sp(0x05, (v >> 16) as u8, false)?;
        self.sp(0x06, (v >> 8) as u8, false)?;
        self.sp(0x07, v as u8, false)
    }
    fn random_address(&self) -> Result<Option<u32>> {
        let h = self.qdev(0x39)?;
        let mu = self.qdev(0x3A)?;
        let l = self.qdev(0x3B)?;
        Ok(match (h, mu, l) {
            (Some(h), Some(mu), Some(l)) => Some((h as u32) << 16 | (mu as u32) << 8 | l as u32),
            _ => None,
        })
    }
    /// 24-step binary search with COMPARE for the smallest randomAddress ≤ search.
    fn find_random(&self) -> Result<Option<u32>> {
        Ok(self.find_random_steps()?.0)
    }
    /// Binary search with COMPARE; also returns every (search address,
    /// COMPARE answered) step so a wrong result can be traced to its step.
    fn find_random_steps(&self) -> Result<(Option<u32>, Vec<(u32, bool)>)> {
        self.search(0xFF_FFFF)?;
        if !self.sp_q(0x03, 0)? {
            return Ok((None, vec![(0xFF_FFFF, false)]));
        }
        let mut steps = vec![];
        let (mut lo, mut hi) = (0u32, 0xFF_FFFFu32);
        while lo < hi {
            let mid = (lo + hi) / 2;
            self.search(mid)?;
            let yes = self.sp_q(0x03, 0)?;
            steps.push((mid, yes));
            if yes {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        Ok((Some(lo), steps))
    }
    fn short_arg(&self) -> u8 {
        self.o.address & 0x3F
    }
    fn bank0_byte(&self, i: usize) -> Option<u8> {
        self.bank0
            .as_ref()
            .and_then(|b| b.get(i).copied().flatten())
    }
    fn read_bank0(&mut self) -> Result<()> {
        if self.bank0.is_none() {
            self.dtr(1, 0)?;
            self.dtr(0, 0)?;
            let read = dev::cmd(self.addr(), DEVICE, 0x3C);
            let mut out = vec![];
            if let Some(last) = self.bus().query(24, read)?.value() {
                out.push(Some(last));
                for _ in 1..=last.min(0x7F) {
                    out.push(self.bus().query(24, read)?.value());
                }
            }
            self.bank0 = Some(out);
        }
        Ok(())
    }
    fn read_loc(&self, bank: u8, loc: u8) -> Result<Option<u8>> {
        self.dtr(1, bank)?;
        self.dtr(0, loc)?;
        self.qdev(0x3C)
    }
}

struct Runner<'a> {
    env: Option<Env<'a>>,
    opts: Options,
    entries: Vec<CatalogEntry>,
    results: Vec<TestResult>,
    emit: Option<&'a dyn Fn(&TestResult)>,
    total: usize,
    done: usize,
}

impl<'a> Runner<'a> {
    fn record(&mut self, mt: Meta, manual: bool) {
        self.entries.push(CatalogEntry {
            id: mt.id.into(),
            group: mt.group.into(),
            name: mt.name.into(),
            clause: mt.clause.into(),
            manual,
            needs_isolated: mt.isolated,
            slow: mt.slow,
        });
    }
    fn push(&mut self, mt: Meta, status: Status, detail: String, ms: u64) {
        let r = TestResult {
            id: mt.id.into(),
            group: mt.group.into(),
            name: mt.name.into(),
            clause: mt.clause.into(),
            status,
            detail,
            duration_ms: ms,
        };
        if let Some(e) = self.emit {
            e(&r);
        }
        self.results.push(r);
    }
    fn halted(&self) -> bool {
        self.env.as_ref().is_some_and(|e| e.cancelled)
    }
    fn cancel_requested(&self) -> bool {
        self.env
            .as_ref()
            .is_some_and(|e| e.ctx.cancel.load(Ordering::Relaxed))
    }
    /// An automated test.
    fn t(&mut self, mt: Meta, body: impl FnOnce(&mut Env) -> Result<Out>) {
        self.record(mt, false);
        if self.env.is_none() || self.halted() || !self.opts.selects(mt.id) {
            return;
        }
        // Cancel is checked before every test, not only inside long ones.
        if self.cancel_requested() {
            self.env.as_mut().unwrap().cancelled = true;
            return;
        }
        let skip = if mt.isolated && !self.opts.isolated_bus {
            Some("Needs the bus to be isolated (only the device under test). Tick 'Isolated bus' to run.")
        } else if mt.slow && !self.opts.include_slow {
            Some("Slow test; tick 'Include slow tests' to run.")
        } else {
            None
        };
        if let Some(why) = skip {
            self.push(mt, Status::Skip, why.to_string(), 0);
            self.done += 1;
            return;
        }
        self.step_msg(mt.name);
        let t0 = Instant::now();
        let res = body(self.env.as_mut().unwrap());
        let ms = t0.elapsed().as_millis() as u64;
        // A test cut short by Cancel gives no result (it may have stopped
        // half-way, e.g. an SSH call killed).
        if self.cancel_requested() {
            self.env.as_mut().unwrap().cancelled = true;
            return;
        }
        match res {
            Ok((s, d)) => self.push(mt, s, d, ms),
            Err(DongleError::Other(e)) if e == "cancelled" => {
                self.env.as_mut().unwrap().cancelled = true;
            }
            Err(e @ (DongleError::NotConnected | DongleError::Timeout)) => {
                self.push(mt, Status::Fail, format!("Interface error: {e}"), ms);
                self.env.as_mut().unwrap().cancelled = true;
            }
            Err(e) => self.push(mt, Status::Fail, format!("Bus error: {e}"), ms),
        }
        self.done += 1;
        // Leave the bus tidy between tests.
        let env = self.env.as_mut().unwrap();
        let _ = env.bus().send(24, dev::special(0x00, 0), false);
    }
    /// A checklist row that cannot be automated.
    fn manual(&mut self, mt: Meta, how: &'static str) {
        self.record(mt, true);
        if self.env.is_some()
            && !self.halted()
            && !self.cancel_requested()
            && self.opts.selects(mt.id)
        {
            self.push(mt, Status::Manual, how.to_string(), 0);
        }
    }
    fn step_msg(&self, name: &str) {
        if let Some(env) = &self.env {
            let f = if self.total > 0 {
                self.done as f32 / self.total as f32
            } else {
                0.0
            };
            (env.ctx.progress)(Progress {
                phase: "compliance".into(),
                message: name.to_string(),
                fraction: f.min(0.99),
            });
        }
    }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// Every test in order, for listing as "Not run".
pub fn catalog() -> Vec<CatalogEntry> {
    let mut r = Runner {
        env: None,
        opts: Options::default(),
        entries: vec![],
        results: vec![],
        emit: None,
        total: 0,
        done: 0,
    };
    suite(&mut r);
    r.entries
}

/// Run the whole suite against the device at `opts.address`.
pub fn run(ctx: &Ctx, opts: &Options, emit: &dyn Fn(&TestResult)) -> Result<Report> {
    run_with_prompt(ctx, opts, emit, &|_| false)
}

/// As [`run`], with `prompt` to ask the operator for manual steps (the
/// power-cycle test). `prompt` blocks until the operator answers and returns
/// false to skip.
pub fn run_with_prompt(
    ctx: &Ctx,
    opts: &Options,
    emit: &dyn Fn(&TestResult),
    prompt: &dyn Fn(&str) -> bool,
) -> Result<Report> {
    if opts.address != 0xFD && opts.address > 63 {
        return Err(DongleError::Other(
            "address must be 0-63, or 0xFD for an unaddressed device".into(),
        ));
    }
    if opts.address == 0xFD && !opts.isolated_bus {
        return Err(DongleError::Other(
            "Testing an unaddressed device (broadcast) needs 'Isolated bus'".into(),
        ));
    }
    let total = catalog().iter().filter(|c| opts.selects(&c.id)).count();
    if total == 0 {
        return Err(DongleError::Other(format!(
            "'Only' matches no test: {}",
            opts.only.trim()
        )));
    }
    let (scope, scope_err) = if opts.scope.trim().is_empty() {
        (None, None)
    } else {
        match scope::open(&opts.scope) {
            Ok(s) => (Some(s), None),
            Err(e) => (None, Some(e.to_string())),
        }
    };
    let env = Env {
        ctx,
        o: opts,
        bank0: None,
        random_values: vec![],
        cancelled: false,
        scope,
        scope_err,
        captures: vec![],
        prompt,
        qcs_ok: None,
        pc: None,
    };
    let mut r = Runner {
        env: Some(env),
        opts: opts.clone(),
        entries: vec![],
        results: vec![],
        emit: Some(emit),
        total,
        done: 0,
    };
    ctx.bus.note(&format!(
        "Compliance run started (device {})",
        if opts.address == 0xFD {
            "unaddressed".to_string()
        } else {
            format!("A{}", opts.address)
        }
    ));
    suite(&mut r);
    // Leave the device out of initialisation.
    let _ = ctx.bus.send(24, dev::special(0x00, 0), false);
    let env = r.env.take().unwrap();
    let mut s = Summary::default();
    for t in &r.results {
        match t.status {
            Status::Pass => s.pass += 1,
            Status::Fail => s.fail += 1,
            Status::Warn => s.warn += 1,
            Status::Skip => s.skip += 1,
            Status::Manual => s.manual += 1,
            Status::Info => s.info += 1,
        }
    }
    (ctx.progress)(Progress {
        phase: "compliance".into(),
        message: "Done".into(),
        fraction: 1.0,
    });
    ctx.bus.note(&format!(
        "Compliance run finished: {} pass, {} fail, {} warn",
        s.pass, s.fail, s.warn
    ));
    Ok(Report {
        address: opts.address,
        results: r.results,
        summary: s,
        random_values: env.random_values,
        cancelled: env.cancelled,
    })
}

// ---------------------------------------------------------------------------
// Reserved command tables (DiiA 103 test procedure)
// ---------------------------------------------------------------------------

/// Reserved device-command opcode ranges (inclusive) at instance byte 0xFE.
const RESERVED_CMD: &[(u8, u8)] = &[
    (0x02, 0x0F),
    (0x12, 0x13),
    (0x21, 0x21),
    (0x25, 0x2F),
    (0x4A, 0x60),
    (0x62, 0x83),
    (0x85, 0x8D),
    (0x90, 0xFF),
];
/// Reserved special-command first bytes (address byte) with their second-byte ranges.
const RESERVED_SPECIAL: &[(u8, u8, u8)] = &[
    (0xC1, 0x0B, 0x1F),
    (0xC1, 0x22, 0x2F),
    (0xC1, 0x34, 0xFF),
    (0xC3, 0x00, 0xFF),
    (0xCB, 0x00, 0xFF),
    (0xCD, 0x00, 0xFF),
    (0xCF, 0x00, 0xFF),
    (0xD1, 0x00, 0xFF),
    (0xD3, 0x00, 0xFF),
    (0xD5, 0x00, 0xFF),
    (0xD7, 0x00, 0xFF),
    (0xD9, 0x00, 0xFF),
    (0xDB, 0x00, 0xFF),
    (0xDD, 0x00, 0xFF),
    (0xDF, 0x00, 0xFF),
];
const OPCODE_BYTES: [u8; 10] = [0, 1, 3, 5, 9, 17, 33, 65, 129, 255];

fn reserved_opcodes(full: bool) -> Vec<u8> {
    let mut v = vec![];
    for &(a, b) in RESERVED_CMD {
        if full {
            v.extend(a..=b);
        } else {
            v.push(a);
            v.push(b);
            v.push(a + (b - a) / 2);
        }
    }
    v.sort_unstable();
    v.dedup();
    v
}

// ---------------------------------------------------------------------------
// NIST SP 800-22 subset (same checks as the DiiA randomisation test)
// ---------------------------------------------------------------------------

fn erfc(x: f64) -> f64 {
    // Numerical Recipes erfc (fractional error < 1.2e-7); plenty for p >= 0.01.
    let z = x.abs();
    let t = 1.0 / (1.0 + 0.5 * z);
    let r = t
        * (-z * z - 1.26551223
            + t * (1.00002368
                + t * (0.37409196
                    + t * (0.09678418
                        + t * (-0.18628806
                            + t * (0.27886807
                                + t * (-1.13520398
                                    + t * (1.48851587 + t * (-0.82215223 + t * 0.17087277)))))))))
            .exp();
    if x >= 0.0 {
        r
    } else {
        2.0 - r
    }
}

fn ln_gamma(x: f64) -> f64 {
    // Lanczos approximation.
    const G: [f64; 6] = [
        76.18009172947146,
        -86.50532032941677,
        24.01409824083091,
        -1.231739572450155,
        0.1208650973866179e-2,
        -0.5395239384953e-5,
    ];
    let mut y = x;
    let tmp = x + 5.5 - (x + 0.5) * (x + 5.5).ln();
    let mut ser = 1.000000000190015;
    for g in G {
        y += 1.0;
        ser += g / y;
    }
    -tmp + (2.5066282746310005 * ser / x).ln()
}

fn igamc(a: f64, x: f64) -> f64 {
    if x <= 0.0 {
        return 1.0;
    }
    if x < a + 1.0 {
        let (mut term, mut sum, mut n) = (1.0 / a, 1.0 / a, a);
        for _ in 0..1000 {
            n += 1.0;
            term *= x / n;
            sum += term;
            if term.abs() < sum.abs() * 1e-15 {
                break;
            }
        }
        return 1.0 - sum * (-x + a * x.ln() - ln_gamma(a)).exp();
    }
    let mut b = x + 1.0 - a;
    let mut c = 1e300;
    let mut d = 1.0 / b;
    let mut h = d;
    for i in 1..1000 {
        let an = -(i as f64) * (i as f64 - a);
        b += 2.0;
        d = an * d + b;
        if d.abs() < 1e-300 {
            d = 1e-300;
        }
        c = b + an / c;
        if c.abs() < 1e-300 {
            c = 1e-300;
        }
        d = 1.0 / d;
        let delta = d * c;
        h *= delta;
        if (delta - 1.0).abs() < 1e-15 {
            break;
        }
    }
    (-x + a * x.ln() - ln_gamma(a)).exp() * h
}

fn bits_of(v: &[u32]) -> Vec<u8> {
    v.iter()
        .flat_map(|x| (0..24).rev().map(move |i| ((x >> i) & 1) as u8))
        .collect()
}

/// p-values of the NIST frequency, block-frequency (M=100) and runs tests.
pub fn nist_p_values(vals: &[u32]) -> (f64, f64, f64) {
    let b = bits_of(vals);
    let n = b.len() as f64;
    let s: i64 = b.iter().map(|&x| if x == 1 { 1 } else { -1 }).sum();
    let freq = erfc((s.abs() as f64) / n.sqrt() / std::f64::consts::SQRT_2);
    let m = 100usize;
    let nb = b.len() / m;
    let chi: f64 = (0..nb)
        .map(|i| {
            let pi = b[i * m..(i + 1) * m].iter().map(|&x| x as f64).sum::<f64>() / m as f64;
            (pi - 0.5) * (pi - 0.5)
        })
        .sum::<f64>()
        * 4.0
        * m as f64;
    let block = igamc(nb as f64 / 2.0, chi / 2.0);
    let pi = b.iter().map(|&x| x as f64).sum::<f64>() / n;
    let runs = if (pi - 0.5).abs() >= 2.0 / n.sqrt() {
        0.0
    } else {
        let v = 1.0 + b.windows(2).filter(|w| w[0] != w[1]).count() as f64;
        erfc((v - 2.0 * n * pi * (1.0 - pi)).abs() / (2.0 * (2.0 * n).sqrt() * pi * (1.0 - pi)))
    };
    (freq, block, runs)
}

// ---------------------------------------------------------------------------
// The suite
// ---------------------------------------------------------------------------

const G_ID: &str = "Identity";
const G_B0: &str = "Memory bank 0";
const G_RST: &str = "Reset & defaults";
const G_CFG: &str = "Configuration commands";
const G_RSV: &str = "Reserved commands";
const G_FRM: &str = "Frame size";
const G_ADR: &str = "Addressing";
const G_RND: &str = "Randomisation";
const G_303: &str = "303 occupancy instance";
const G_SC: &str = "Oscilloscope (Siglent)";
const G_MAN: &str = "Bench checklist (not testable here)";
const G_EV: &str = "Events (via QCS test_link)";
const G_PC: &str = "Power cycle (manual, last)";

fn hx(v: Option<u8>) -> String {
    v.map_or("no answer".into(), |x| format!("0x{x:02X}"))
}

fn scope_capture(e: &mut Env, sc: &mut dyn Instrument) -> Result<Out> {
    let idn = sc.query("*IDN?")?;
    scope::configure(sc)?;
    let mut problems = vec![];
    const N: usize = 5;
    for k in 0..N {
        e.stop_check()?;
        (e.ctx.progress)(Progress {
            phase: "compliance".into(),
            message: format!("Scope capture {}/{N}", k + 1),
            fraction: 0.5,
        });
        scope::arm(sc)?;
        let fwd = dev::cmd(e.addr(), DEVICE, 0x30);
        let ans = e.bus().query(24, fwd)?.value();
        sc.on_transaction(fwd, ans);
        if !scope::wait_done(sc, Duration::from_secs(4))? {
            problems.push(format!(
                "capture {}: scope did not trigger (probe on the bus? trigger 8 V falling)",
                k + 1
            ));
            continue;
        }
        let w = scope::fetch(sc)?;
        match scope::analyse(&w) {
            Ok(a) => e.captures.push(Capture {
                forward: fwd,
                answer: ans,
                a,
            }),
            Err(m) => problems.push(format!("capture {}: {m}", k + 1)),
        }
    }
    let answered = e.captures.iter().filter(|c| c.answer.is_some()).count();
    let text = format!(
        "{idn}: {} of {N} captures analysed, DUT answered in {answered}",
        e.captures.len()
    );
    if problems.is_empty() {
        pass(text)
    } else {
        fail(format!("{text}. {}", problems.join("; ")))
    }
}

fn mm(v: impl Iterator<Item = f64>) -> Option<(f64, f64)> {
    v.fold(None, |a: Option<(f64, f64)>, x| {
        Some(a.map_or((x, x), |(lo, hi)| (lo.min(x), hi.max(x))))
    })
}

fn no_capture() -> Result<Out> {
    Ok((
        Status::Skip,
        "No scope capture (set a scope address; see SC-02)".into(),
    ))
}

fn scope_suite(r: &mut Runner) {
    r.t(m("SC-01", G_SC, "Scope reachable and configured (CH1 5 V/div, 5 ms/div, falling-edge single trigger)", "Siglent SCPI"), |e| {
        if e.o.scope.trim().is_empty() {
            return Ok((Status::Skip, "No scope address set. Enter the scope IP in the Compliance tab (or 'mock' to try it).".into()));
        }
        if let Some(m) = &e.scope_err {
            return fail(m.clone());
        }
        let mut sc = e.scope.take().unwrap();
        let q = sc.query("*IDN?");
        e.scope = Some(sc);
        info(q?)
    });
    r.t(
        m(
            "SC-02",
            G_SC,
            "Capture 5 × QUERY DEVICE STATUS (forward frame + DUT answer)",
            "Siglent SCPI",
        ),
        |e| {
            let Some(mut sc) = e.scope.take() else {
                return no_capture();
            };
            let res = scope_capture(e, sc.as_mut());
            e.scope = Some(sc);
            res
        },
    );
    r.t(
        m(
            "SC-03",
            G_SC,
            "Bus levels: high 9.5–22.5 V, low ≤ 6.5 V, no overshoot above 22.5 V",
            "101 §8 (indicative: 8-bit scope)",
        ),
        |e| {
            if e.captures.is_empty() {
                return no_capture();
            }
            let hi = mm(e.captures.iter().map(|c| c.a.high as f64)).unwrap();
            let lo = mm(e.captures.iter().map(|c| c.a.low as f64)).unwrap();
            let pk = e
                .captures
                .iter()
                .map(|c| c.a.peak as f64)
                .fold(f64::MIN, f64::max);
            let text = format!(
                "high {:.1}–{:.1} V, low {:.1}–{:.1} V, peak {:.1} V",
                hi.0, hi.1, lo.0, lo.1, pk
            );
            if hi.0 < 9.5 || hi.1 > 22.5 || lo.1 > 6.5 {
                fail(text)
            } else if pk > 22.5 {
                warn(format!(
                    "{text}: peak above 22.5 V (ringing or 8-bit quantisation; check on the scope)"
                ))
            } else {
                pass(text)
            }
        },
    );
    r.t(m("SC-04", G_SC, "DUT answer timing: half-bit 400–433.3 µs, double 800–866.7 µs", "101 8.3.1 Table 21 (input device backward frames, timed at 8.0 V)"), |e| {
        if e.captures.is_empty() {
            return no_capture();
        }
        let ans: Vec<_> = e.captures.iter().filter(|c| c.answer.is_some()).filter_map(|c| c.a.frames.get(1)).collect();
        if ans.is_empty() {
            return fail("The DUT's answer frame was not seen on the scope. Probe on the bus? Wrong address?");
        }
        let short = mm(ans.iter().flat_map(|f| [f.short_us.0, f.short_us.1])).unwrap();
        let long = mm(ans.iter().filter(|f| f.n_long > 0).flat_map(|f| [f.long_us.0, f.long_us.1]));
        let mut bad = vec![];
        if short.0 < 400.0 || short.1 > 433.3 {
            bad.push(format!("half-bit {:.1}–{:.1} µs (limit 400–433.3)", short.0, short.1));
        }
        if let Some(l) = long {
            if l.0 < 800.0 || l.1 > 866.7 {
                bad.push(format!("double {:.1}–{:.1} µs (limit 800–866.7)", l.0, l.1));
            }
        }
        let lo = mm(ans.iter().filter(|f| f.low_us.1 > 0.0).flat_map(|f| [f.low_us.0, f.low_us.1]));
        let hi = mm(ans.iter().filter(|f| f.high_us.1 > 0.0).flat_map(|f| [f.high_us.0, f.high_us.1]));
        let lvl = e.captures.iter().find(|c| c.answer.is_some()).map_or(0.0, |c| c.a.timing_level);
        let split = format!(
            "tLOW {}, tHIGH {} (timed at {:.1} V)",
            lo.map_or("–".into(), |x| format!("{:.1}–{:.1} µs", x.0, x.1)),
            hi.map_or("–".into(), |x| format!("{:.1}–{:.1} µs", x.0, x.1)),
            lvl
        );
        let text = format!("half-bit {:.1}–{:.1} µs{}; {split}; {} frame(s)", short.0, short.1, long.map_or(String::new(), |l| format!(", double {:.1}–{:.1} µs", l.0, l.1)), ans.len());
        bad.push(split);
        verdict(bad.len() == 1, text, bad.join("; "))
    });
    r.t(m("SC-05", G_SC, "DUT rise and fall times (10–90 %) 3–25 µs", "101 §8 slopes (indicative)"), |e| {
        if e.captures.is_empty() {
            return no_capture();
        }
        let ans: Vec<_> = e.captures.iter().filter(|c| c.answer.is_some()).filter_map(|c| c.a.frames.get(1)).collect();
        if ans.is_empty() {
            return fail("The DUT's answer frame was not seen on the scope");
        }
        let rise = mm(ans.iter().flat_map(|f| f.rise_us.iter().copied()));
        let fall = mm(ans.iter().flat_map(|f| f.fall_us.iter().copied()));
        let (Some(rs), Some(fl)) = (rise, fall) else { return fail("No edges found in the answer frame") };
        let text = format!("rise {:.1}–{:.1} µs, fall {:.1}–{:.1} µs", rs.0, rs.1, fl.0, fl.1);
        let ok = rs.0 >= 3.0 && rs.1 <= 25.0 && fl.0 >= 3.0 && fl.1 <= 25.0;
        if ok {
            pass(text)
        } else {
            fail(format!("{text} (limit 3–25 µs). Scope sampling may blur very fast edges; verify with ProbitLab2."))
        }
    });
    r.t(
        m(
            "SC-06",
            G_SC,
            "Answer settling time: 7–22 Te after the forward frame",
            "101 §8 timing",
        ),
        |e| {
            if e.captures.is_empty() {
                return no_capture();
            }
            let gaps: Vec<f64> = e
                .captures
                .iter()
                .filter(|c| c.answer.is_some())
                .filter_map(|c| match (c.a.frames.first(), c.a.frames.get(1)) {
                    (Some(f), Some(b)) => Some((b.t_start - f.t_end) / (f.te_us * 1e-6)),
                    _ => None,
                })
                .collect();
            let Some(g) = mm(gaps.iter().copied()) else {
                return fail("No forward + answer frame pair on the scope");
            };
            verdict(
                g.0 >= 7.0 && g.1 <= 22.0,
                format!("{:.1}–{:.1} Te", g.0, g.1),
                format!("{:.1}–{:.1} Te (limit 7–22)", g.0, g.1),
            )
        },
    );
    r.t(
        m(
            "SC-07",
            G_SC,
            "Scope decode matches what the dongle sent and received",
            "sanity check of probe and decoder",
        ),
        |e| {
            if e.captures.is_empty() {
                return no_capture();
            }
            let mut bad = vec![];
            for (k, c) in e.captures.iter().enumerate() {
                match c.a.frames.first() {
                    Some(f) if f.bits == 24 && f.value == c.forward => {}
                    Some(f) => bad.push(format!(
                        "capture {}: forward decoded {} bits 0x{:X}, sent 0x{:06X}",
                        k + 1,
                        f.bits,
                        f.value,
                        c.forward
                    )),
                    None => bad.push(format!("capture {}: no forward frame", k + 1)),
                }
                if let Some(a) = c.answer {
                    match c.a.frames.get(1) {
                        Some(f) if f.bits == 8 && f.value == a as u32 => {}
                        Some(f) => bad.push(format!(
                            "capture {}: answer decoded {} bits 0x{:X}, dongle saw 0x{a:02X}",
                            k + 1,
                            f.bits,
                            f.value
                        )),
                        None => bad.push(format!(
                            "capture {}: answer 0x{a:02X} not on the scope",
                            k + 1
                        )),
                    }
                }
            }
            verdict(
                bad.is_empty(),
                "Scope and dongle agree on every frame",
                bad.join("; "),
            )
        },
    );
    r.t(
        m(
            "SC-08",
            G_SC,
            "Dongle forward-frame timing (reference for the measurement)",
            "info",
        ),
        |e| {
            if e.captures.is_empty() {
                return no_capture();
            }
            let f: Vec<_> = e
                .captures
                .iter()
                .filter_map(|c| c.a.frames.first())
                .collect();
            let Some(s) = mm(f.iter().flat_map(|x| [x.short_us.0, x.short_us.1])) else {
                return fail("No forward frame");
            };
            info(format!(
                "half-bit {:.1}–{:.1} µs (Lunatone interface; should sit at about 416.7 µs)",
                s.0, s.1
            ))
        },
    );
}

fn suite(r: &mut Runner) {
    // ----------------------------------------------------------- Identity
    r.t(m("ID-01", G_ID, "Device answers on its address", "103 addressing"), |e| {
        let s = e.qdev(0x30)?;
        match s {
            Some(v) => pass(format!("QUERY DEVICE STATUS = 0x{v:02X}")),
            None => fail("No answer to QUERY DEVICE STATUS. Wrong address, or device not powered/present."),
        }
    });
    r.t(
        m(
            "ID-02",
            G_ID,
            "QUERY VERSION NUMBER = 0x0C (103 ed2, v3.0)",
            "103 Table 19; DiiA preamble",
        ),
        |e| {
            let v = e.qdev(0x34)?;
            match v {
                Some(0x0C) => pass("0x0C"),
                Some(0x08) => {
                    fail("0x08 = IEC 62386-103 ed1 (v2.0). DALI-2 certification today needs 0x0C.")
                }
                other => fail(format!("{} (expected 0x0C)", hx(other))),
            }
        },
    );
    r.t(
        m(
            "ID-03",
            G_ID,
            "Number of instances ≥ 1",
            "103 QUERY NUMBER OF INSTANCES",
        ),
        |e| match e.qdev(0x35)? {
            Some(n) if n >= 1 => pass(format!("{n} instance(s)")),
            other => fail(format!("{} (expected ≥ 1)", hx(other))),
        },
    );
    r.t(
        m(
            "ID-04",
            G_ID,
            "Instance 0 is type 3 (occupancy sensor)",
            "303 Table 8",
        ),
        |e| {
            let t = e.qi(0x80)?;
            verdict(
                t == Some(3),
                "instanceType 3",
                format!("QUERY INSTANCE TYPE = {}", hx(t)),
            )
        },
    );
    r.t(
        m(
            "ID-05",
            G_ID,
            "QUERY EXTENDED VERSION NUMBER (type 3) = 0x08 (303 ed1) or 0x09 (303 Amd1)",
            "303 Table 7; 303 Amd1; 103 0x47",
        ),
        |e| {
            e.dtr(0, 3)?;
            let v = e.qdev(0x47)?;
            match v {
                Some(0x08) => pass("0x08 = 303 ed1 (v2.0)"),
                Some(0x09) => {
                    pass("0x09 = 303 Amd1 (v2.1); the Amd1 commands are checked in CF-10")
                }
                other => fail(format!("{} (expected 0x08 or 0x09)", hx(other))),
            }
        },
    );
    r.t(
        m(
            "ID-06",
            G_ID,
            "QUERY DEVICE CAPABILITIES answers",
            "103 0x46",
        ),
        |e| match e.qdev(0x46)? {
            Some(v) => info(format!(
                "0x{v:02X} (bit0 application controller, bit1 input device, bit2 …)"
            )),
            None => fail("No answer"),
        },
    );
    r.t(
        m(
            "ID-07",
            G_ID,
            "Operating mode is 0 (no manufacturer mode)",
            "103 operatingMode",
        ),
        |e| {
            let v = e.qdev(0x3E)?;
            verdict(
                v == Some(0),
                "0",
                format!("QUERY OPERATING MODE = {}", hx(v)),
            )
        },
    );
    r.t(
        m(
            "ID-08",
            G_ID,
            "Instance resolution is 1–255",
            "103 Table 20; 303 Table 8",
        ),
        |e| {
            let v = e.qi(0x81)?;
            verdict(
                matches!(v, Some(x) if x >= 1),
                format!("resolution {}", hx(v)),
                format!("QUERY RESOLUTION = {}", hx(v)),
            )
        },
    );
    r.t(
        m(
            "ID-09",
            G_ID,
            "Input value is one of 0x00, 0x55, 0xAA, 0xFF",
            "303 Table 9 (inputValue)",
        ),
        |e| {
            let v = e.qi(0x8C)?;
            match v {
                Some(0x00 | 0x55 | 0xAA | 0xFF) => pass(hx(v)),
                other => fail(format!("QUERY INPUT VALUE = {}", hx(other))),
            }
        },
    );

    // ------------------------------------------------------- Memory bank 0
    r.t(m("B0-01", G_B0, "Last accessible location is 0x1C (or 0x80–0xFE)", "103 §bank 0; DiiA 6.1"), |e| {
        e.read_bank0()?;
        match e.bank0_byte(0) {
            Some(0x1C) => pass("0x1C"),
            Some(v @ 0x80..=0xFE) => pass(format!("0x{v:02X}")),
            Some(v) => fail(format!("0x{v:02X}. Bank 0 must report 0x1C (or 0x80–0xFE); 0x1A is the 103 ed1 layout.")),
            None => fail("Bank 0 location 0 did not answer"),
        }
    });
    r.t(
        m(
            "B0-02",
            G_B0,
            "Location 0x1C is readable",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            e.read_bank0()?;
            let v = e.read_loc(0, 0x1C)?;
            verdict(
                v.is_some(),
                format!("0x1C = {}", hx(v)),
                "Location 0x1C gives no answer. It is mandatory in 103 ed2.",
            )
        },
    );
    r.t(
        m(
            "B0-03",
            G_B0,
            "0x15 (101 version) = 0x0C and 0x17 (103 version) = 0x0C",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            e.read_bank0()?;
            let (a, c) = (e.bank0_byte(0x15), e.bank0_byte(0x17));
            verdict(
                a == Some(0x0C) && c == Some(0x0C),
                "both 0x0C",
                format!("0x15 = {}, 0x17 = {} (both must be 0x0C)", hx(a), hx(c)),
            )
        },
    );
    r.t(
        m(
            "B0-04",
            G_B0,
            "0x16 (102 version) = 0xFF or 0x0C",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            e.read_bank0()?;
            let v = e.bank0_byte(0x16);
            verdict(
                matches!(v, Some(0xFF | 0x0C)),
                hx(v),
                format!("0x16 = {}", hx(v)),
            )
        },
    );
    r.t(m("B0-05", G_B0, "0x18 in 1–64, 0x19 ≤ 64, 0x1A < 0x18", "103 bank 0; DiiA 6.1"), |e| {
        e.read_bank0()?;
        let (d, g, i) = (e.bank0_byte(0x18), e.bank0_byte(0x19), e.bank0_byte(0x1A));
        let ok = matches!((d, g, i), (Some(d), Some(g), Some(i)) if (1..=64).contains(&d) && g <= 64 && i < d);
        verdict(ok, format!("device units {}, gear units {}, index {}", hx(d), hx(g), hx(i)), format!("device units {}, gear units {}, index {}", hx(d), hx(g), hx(i)))
    });
    r.t(
        m(
            "B0-06",
            G_B0,
            "0x1B (if present) is 192–255",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            e.read_bank0()?;
            match e.bank0_byte(0x1B) {
                None => info("Not implemented (optional)"),
                Some(v) if v >= 192 => pass(hx(Some(v))),
                Some(v) => fail(format!("0x{v:02X}")),
            }
        },
    );
    r.t(
        m(
            "B0-07",
            G_B0,
            "Location 0x01 does not answer",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            let v = e.read_loc(0, 0x01)?;
            verdict(
                v.is_none(),
                "No answer",
                format!("Location 0x01 answered {}", hx(v)),
            )
        },
    );
    r.t(
        m(
            "B0-08",
            G_B0,
            "Locations 0x1D–0x7F and 0xFF do not answer",
            "103 bank 0; DiiA 6.1",
        ),
        |e| {
            e.read_bank0()?;
            if matches!(e.bank0_byte(0), Some(0x80..=0xFE)) {
                return info("Skipped: bank 0 is longer than 0x1C");
            }
            let mut bad = vec![];
            for loc in (0x1Du8..=0x7F).chain([0xFF]) {
                e.stop_check()?;
                if let Some(v) = e.read_loc(0, loc)? {
                    bad.push(format!("0x{loc:02X}={v:02X}"));
                    if bad.len() >= 6 {
                        break;
                    }
                }
            }
            verdict(
                bad.is_empty(),
                "No answers",
                format!("Answers where none are allowed: {}", bad.join(", ")),
            )
        },
    );
    r.t(
        m(
            "B0-09",
            G_B0,
            "READ MEMORY LOCATION increments DTR0, leaves DTR1/DTR2",
            "103 READ MEMORY LOCATION",
        ),
        |e| {
            e.dtr(2, 0x55)?;
            e.dtr(1, 0)?;
            e.dtr(0, 0x05)?;
            e.qdev(0x3C)?;
            let d = e.dtrs()?;
            verdict(
                d == [Some(6), Some(0), Some(0x55)],
                "DTR0 5→6, DTR1 0, DTR2 0x55",
                format!(
                    "DTR0/1/2 = {}, {}, {} (expected 0x06, 0x00, 0x55)",
                    hx(d[0]),
                    hx(d[1]),
                    hx(d[2])
                ),
            )
        },
    );
    r.t(
        m(
            "B0-10",
            G_B0,
            "GTIN set; firmware/hardware version present",
            "DiiA product submission",
        ),
        |e| {
            e.read_bank0()?;
            let g: Vec<Option<u8>> = (3..9).map(|i| e.bank0_byte(i)).collect();
            let gtin_ok = g.iter().all(Option::is_some) && g.iter().any(|x| x != &Some(0));
            let fw = (e.bank0_byte(9), e.bank0_byte(10));
            let hw = (e.bank0_byte(0x13), e.bank0_byte(0x14));
            let text = format!(
                "GTIN {}; firmware {}.{}; hardware {}.{}",
                g.iter()
                    .map(|x| x.map_or("??".into(), |v| format!("{v:02X}")))
                    .collect::<String>(),
                fw.0.map_or("?".into(), |v| v.to_string()),
                fw.1.map_or("?".into(), |v| v.to_string()),
                hw.0.map_or("?".into(), |v| v.to_string()),
                hw.1.map_or("?".into(), |v| v.to_string())
            );
            if gtin_ok {
                info(text)
            } else {
                warn(format!(
                    "{text}. GTIN is empty. Each certified product needs a unique GTIN."
                ))
            }
        },
    );

    // ----------------------------------------------------- Reset & defaults
    r.t(
        m(
            "RS-01",
            G_RST,
            "RESET is ignored when sent only once",
            "103 config command rule",
        ),
        |e| {
            e.dtr(0, 1)?;
            e.bus().send(24, dev::cmd(e.addr(), DEVICE, 0x10), false)?;
            e.wait(450)?;
            let d0 = e.qdev(0x36)?;
            verdict(
                d0 == Some(1),
                "DTR0 kept: single RESET ignored",
                format!(
                    "DTR0 = {} after a single RESET frame (should stay 0x01)",
                    hx(d0)
                ),
            )
        },
    );
    r.t(m("RS-02", G_RST, "Second config frame later than 100 ms is not accepted", "103 config command rule"), |e| {
        e.dtr(0, 7)?;
        e.bus().send(24, dev::cmd(e.addr(), DEVICE, 0x10), false)?;
        e.wait(250)?;
        e.bus().send(24, dev::cmd(e.addr(), DEVICE, 0x10), false)?;
        e.wait(450)?;
        let d0 = e.qdev(0x36)?;
        verdict(d0 == Some(7), "Two RESET frames 250 ms apart ignored", format!("DTR0 = {}: RESET accepted although the frames were 250 ms apart (limit 100 ms)", hx(d0)))
    });
    r.t(m("RS-03", G_RST, "RESET and QUERY RESET STATE", "103 0x10 / 0x48"), |e| {
        e.reset()?;
        match e.qdev(0x48)? {
            Some(_) => pass("resetState TRUE after RESET"),
            None => fail("QUERY RESET STATE (0x48) gives no answer after RESET. In 103 ed2 resetState is computed from the variables; many DiiA tests rely on it."),
        }
    });
    r.t(
        m(
            "RS-04",
            G_RST,
            "resetState becomes FALSE after changing an NVM variable, TRUE after RESET",
            "103 9.17.2 bit 6",
        ),
        |e| {
            // resetState only looks at NVM variables with a reset value; DTRs are
            // RAM and do not count. Change the instance event priority (reset
            // 4); the event scheme is unsuitable because 103 9.7.3 can revert it.
            e.reset()?;
            e.dtr(0, 3)?;
            e.cfg(0, 0x61)?;
            let a = e.reset_state()?;
            e.reset()?;
            let b = e.reset_state()?;
            verdict(
                !a && b,
                "eventPriority=3 → FALSE; RESET → TRUE",
                format!("after eventPriority=3: {a}; after RESET: {b} (expected false, true)"),
            )
        },
    );
    r.t(
        m("RS-05", G_RST, "DTR0–DTR2 = 0 after RESET", "103 Table 19"),
        |e| {
            e.dtr(1, 9)?;
            e.dtr(2, 9)?;
            e.reset()?;
            let d = e.dtrs()?;
            verdict(
                d == [Some(0); 3],
                "all 0",
                format!("DTR0/1/2 = {}, {}, {}", hx(d[0]), hx(d[1]), hx(d[2])),
            )
        },
    );
    r.t(
        m(
            "RS-06",
            G_RST,
            "randomAddress = 0xFFFFFF after RESET",
            "103 Table 19",
        ),
        |e| {
            e.reset()?;
            let v = e.random_address()?;
            verdict(
                v == Some(0xFF_FFFF),
                "0xFFFFFF",
                format!("{}", v.map_or("no answer".into(), |x| format!("0x{x:06X}"))),
            )
        },
    );
    r.t(
        m(
            "RS-07",
            G_RST,
            "deviceGroups = 0 and quiescent mode off after RESET",
            "103 Table 19",
        ),
        |e| {
            e.reset()?;
            let g: Vec<_> = (0x41..=0x44).map(|op| e.qdev(op)).collect::<Result<_>>()?;
            let q = e.yes(DEVICE, 0x40)?;
            verdict(
                g.iter().all(|x| *x == Some(0)) && !q,
                "groups 0, quiescent off",
                format!(
                    "groups {:?}, quiescent {q}",
                    g.iter().map(|x| hx(*x)).collect::<Vec<_>>()
                ),
            )
        },
    );
    r.t(
        m(
            "RS-08",
            G_RST,
            "Status after RESET: no errors, resetState bit set",
            "103 QUERY DEVICE STATUS",
        ),
        |e| {
            e.reset()?;
            let Some(s) = e.qdev(0x30)? else {
                return fail("No answer to QUERY DEVICE STATUS");
            };
            let rs = e.reset_state()?;
            let mut p = vec![];
            if s & 0x01 != 0 {
                p.push("inputDeviceError set");
            }
            if s & 0x10 != 0 {
                p.push("applicationControllerError set");
            }
            if (s & 0x40 != 0) != rs {
                p.push("status bit 6 differs from QUERY RESET STATE");
            }
            verdict(
                p.is_empty(),
                format!("status 0x{s:02X}"),
                format!("status 0x{s:02X}: {}", p.join("; ")),
            )
        },
    );
    r.t(
        m(
            "RS-09",
            G_RST,
            "Instance defaults after RESET: groups MASK, active, scheme 0",
            "103 Table 20",
        ),
        |e| {
            e.reset()?;
            let g: Vec<_> = [0x88, 0x89, 0x8A]
                .iter()
                .map(|&op| e.qi(op))
                .collect::<Result<_>>()?;
            let act = e.yes(0, 0x86)?;
            let sch = e.qi(0x8B)?;
            let mut p = vec![];
            if !g.iter().all(|x| *x == Some(0xFF)) {
                p.push(format!(
                    "instance groups {:?} (expected MASK)",
                    g.iter().map(|x| hx(*x)).collect::<Vec<_>>()
                ));
            }
            if !act {
                p.push("instance not active".into());
            }
            if sch != Some(0) {
                p.push(format!("eventScheme {} (expected 0)", hx(sch)));
            }
            verdict(p.is_empty(), "OK", p.join("; "))
        },
    );
    r.t(
        m(
            "RS-10",
            G_RST,
            "QUERY INSTANCE ERROR does not answer when there is no error",
            "103 0x82",
        ),
        |e| {
            e.reset()?;
            let v = e.qi(0x82)?;
            verdict(
                v.is_none(),
                "No answer",
                format!(
                    "answered {}: the query must stay silent unless an instance error is present",
                    hx(v)
                ),
            )
        },
    );
    r.t(
        m(
            "RS-11",
            G_RST,
            "eventFilter = 0x03 after RESET; filter bytes 8–23 do not answer",
            "303 Table 3, Table 8; 103 9.7.4",
        ),
        |e| {
            // 303 reduces eventFilter to one byte, so QUERY EVENT FILTER 8-15 and
            // 16-23 must answer NO (103:2022 9.7.4).
            e.reset()?;
            let f = [e.qi(0x90)?, e.qi(0x91)?, e.qi(0x92)?];
            verdict(
                f == [Some(3), None, None],
                "0x03 (occupied + vacant); 8–15 and 16–23 silent",
                format!(
                    "{}, {}, {} (expected 0x03, no answer, no answer)",
                    hx(f[0]),
                    hx(f[1]),
                    hx(f[2])
                ),
            )
        },
    );
    r.t(
        m(
            "RS-12",
            G_RST,
            "eventPriority = 4 after RESET",
            "303 Table 8",
        ),
        |e| {
            e.reset()?;
            let v = e.qi(0x84)?;
            verdict(v == Some(4), "4", format!("{}", hx(v)))
        },
    );
    r.t(
        m(
            "RS-13",
            G_RST,
            "resolution = 2 (303 default)",
            "303 Table 8",
        ),
        |e| {
            let v = e.qi(0x81)?;
            match v {
                Some(2) => pass("2"),
                Some(x) if x >= 1 => warn(format!("{x} (303 default is 2)")),
                other => fail(hx(other)),
            }
        },
    );
    r.t(
        m(
            "RS-14",
            G_RST,
            "tDeadtime = 2 (×50 ms) and tReport = 20 (×1 s) after RESET",
            "303 Table 9",
        ),
        |e| {
            e.reset()?;
            let (d, rp) = (e.qi(0x2C)?, e.qi(0x2E)?);
            match (d, rp) {
                (Some(2), Some(20)) => pass("2 and 20"),
                _ => warn(format!(
                    "deadtime {}, report {} (303 defaults: 0x02, 0x14)",
                    hx(d),
                    hx(rp)
                )),
            }
        },
    );
    r.t(m("RS-15", G_RST, "Presence sensor: tHold is MASK", "303 Table 8 (hold timer: movement sensors only)"), |e| {
        e.reset()?;
        let v = e.qi(0x2D)?;
        match v {
            Some(0xFF) => pass("MASK (presence sensor)"),
            None => warn("No answer. QUERY HOLD TIMER should answer MASK on a presence sensor."),
            Some(x) => warn(format!("0x{x:02X}: a numeric hold timer means the device behaves as a movement sensor (303 state machine Fig. 4, event info bit 3 = 1)")),
        }
    });
    r.t(
        m(
            "RS-16",
            G_RST,
            "Factory-new: no short address, randomAddress 0xFFFFFF",
            "103 Table 19",
        )
        .iso(),
        |e| {
            if !e.o.factory_new {
                return info(
                    "Not run: tick 'Factory-new device' (address 0xFD) to check factory defaults",
                );
            }
            let s = e.qdev(0x30)?;
            let ra = e.random_address()?;
            let ok = matches!(s, Some(v) if v & 0x04 != 0) && ra == Some(0xFF_FFFF);
            verdict(
                ok,
                "shortAddress MASK, randomAddress 0xFFFFFF",
                format!(
                    "status {}, randomAddress {:?}",
                    hx(s),
                    ra.map(|x| format!("0x{x:06X}"))
                ),
            )
        },
    );

    // ---------------------------------------------- Configuration commands
    r.t(
        m(
            "CF-01",
            G_CFG,
            "Config command sent once is ignored (SET EVENT PRIORITY)",
            "103 config command rule",
        ),
        |e| {
            e.reset()?;
            e.dtr(0, 3)?;
            e.bus().send(24, dev::cmd(e.addr(), 0, 0x61), false)?;
            e.wait(120)?;
            let v = e.qi(0x84)?;
            verdict(
                v == Some(4),
                "priority stays 4",
                format!("priority became {}", hx(v)),
            )
        },
    );
    r.t(
        m(
            "CF-02",
            G_CFG,
            "SET EVENT PRIORITY round trip (2–5)",
            "103 0x61 / 0x84",
        ),
        |e| {
            let mut bad = vec![];
            for p in 2..=5u8 {
                e.dtr(0, p)?;
                e.cfg(0, 0x61)?;
                let v = e.qi(0x84)?;
                if v != Some(p) {
                    bad.push(format!("set {p} → {}", hx(v)));
                }
            }
            e.reset()?;
            verdict(bad.is_empty(), "2, 3, 4, 5 accepted", bad.join(", "))
        },
    );
    r.t(
        m(
            "CF-03",
            G_CFG,
            "SET EVENT FILTER: 0x15 round trip; 0xFF (out of range) ignored",
            "303 11.8.2, Table 3; 103 0x68 / 0x90",
        ),
        |e| {
            // Valid value; DTR1/DTR2 must be ignored for a 1-byte filter.
            e.dtr(0, 0x15)?;
            e.dtr(1, 0x55)?;
            e.dtr(2, 0x55)?;
            e.cfg(0, 0x68)?;
            let a = e.qi(0x90)?;
            // Out of range (bits 5–7 set): the command shall be ignored.
            e.dtr(0, 0xFF)?;
            e.cfg(0, 0x68)?;
            let b = e.qi(0x90)?;
            e.reset()?;
            verdict(
                a == Some(0x15) && b == Some(0x15),
                "0x15 stored; 0xFF ignored (still 0x15)",
                format!(
                    "after 0x15: {}; after 0xFF: {} (expected 0x15, 0x15)",
                    hx(a),
                    hx(b)
                ),
            )
        },
    );
    r.t(
        m(
            "CF-04",
            G_CFG,
            "DISABLE / ENABLE INSTANCE",
            "103 0x62 / 0x63 / 0x86",
        ),
        |e| {
            e.cfg(0, 0x63)?;
            let off = e.yes(0, 0x86)?;
            e.cfg(0, 0x62)?;
            let on = e.yes(0, 0x86)?;
            verdict(
                !off && on,
                "disabled → NO, enabled → YES",
                format!("after disable: {off}; after enable: {on}"),
            )
        },
    );
    r.t(
        m(
            "CF-05",
            G_CFG,
            "SET EVENT SCHEME 0–4, with the 103 9.7.3 fallback to scheme 0",
            "103 0x67 / 0x8B; 103 9.7.3",
        ),
        |e| {
            // 103 9.7.3: a scheme that cannot be used reverts to 0 at once
            // (1/2 without a short address, 3 without a device group, 4
            // without instance group 0). Check both sides of each rule.
            let addressed = e.o.address != 0xFD;
            let mut bad = vec![];
            let mut check = |e: &mut Env, s: u8, want: u8, note: &str| -> Result<()> {
                e.dtr(0, s)?;
                e.cfg(0, 0x67)?;
                let v = e.qi(0x8B)?;
                if v != Some(want) {
                    bad.push(format!("set {s} {note} → {} (expected {want})", hx(v)));
                }
                Ok(())
            };
            e.reset()?;
            check(e, 0, 0, "")?;
            let w12 = if addressed { 1 } else { 0 };
            let note12 = if addressed {
                "(addressed)"
            } else {
                "(no short address)"
            };
            check(e, 1, w12, note12)?;
            check(e, 2, if addressed { 2 } else { 0 }, note12)?;
            check(e, 3, 0, "(no device group)")?;
            check(e, 4, 0, "(no instance group)")?;
            // Device group 0 -> scheme 3 usable
            e.dtr(1, 0x01)?;
            e.dtr(2, 0)?;
            e.cfg(DEVICE, 0x19)?;
            check(e, 3, 3, "(in group 0)")?;
            // Instance group 0 = 5 -> scheme 4 usable
            e.dtr(0, 5)?;
            e.cfg(0, 0x64)?;
            check(e, 4, 4, "(instance group 5)")?;
            e.reset()?;
            verdict(
                bad.is_empty(),
                format!(
                    "0 and 3/4 accepted when usable, 3/4 revert to 0 otherwise; 1/2 {}",
                    if addressed {
                        "accepted"
                    } else {
                        "revert to 0 (unaddressed)"
                    }
                ),
                bad.join(", "),
            )
        },
    );
    r.t(
        m(
            "CF-06",
            G_CFG,
            "SET INSTANCE GROUP 0 round trip",
            "103 0x64 / 0x88",
        ),
        |e| {
            e.dtr(0, 5)?;
            e.cfg(0, 0x64)?;
            let v = e.qi(0x88)?;
            e.reset()?;
            verdict(v == Some(5), "5", format!("{}", hx(v)))
        },
    );
    r.t(
        m(
            "CF-07",
            G_CFG,
            "SET DEVICE GROUPS (add / remove)",
            "103 0x19–0x1C / 0x41–0x44",
        ),
        |e| {
            e.dtr(1, 0x01)?;
            e.dtr(2, 0)?;
            e.cfg(DEVICE, 0x19)?;
            let a = e.qdev(0x41)?;
            e.cfg(DEVICE, 0x1B)?;
            let b = e.qdev(0x41)?;
            verdict(
                a == Some(1) && b == Some(0),
                "group 0 added, removed",
                format!("after add {}, after remove {}", hx(a), hx(b)),
            )
        },
    );
    r.t(
        m(
            "CF-08",
            G_CFG,
            "SET DEADTIME / SET REPORT TIMER round trip",
            "303 0x23 / 0x22",
        ),
        |e| {
            e.dtr(0, 6)?;
            e.cfg(0, 0x23)?;
            let d = e.qi(0x2C)?;
            e.dtr(0, 30)?;
            e.cfg(0, 0x22)?;
            let rp = e.qi(0x2E)?;
            e.reset()?;
            verdict(
                d == Some(6) && rp == Some(30),
                "6 and 30",
                format!("deadtime {} (set 6), report {} (set 30)", hx(d), hx(rp)),
            )
        },
    );
    r.t(
        m(
            "CF-09",
            G_CFG,
            "Presence sensor ignores SET HOLD TIMER (stays MASK)",
            "303 tHold",
        ),
        |e| {
            e.dtr(0, 100)?;
            e.cfg(0, 0x21)?;
            let v = e.qi(0x2D)?;
            e.reset()?;
            match v {
                Some(0xFF) => pass("hold timer stays MASK"),
                other => warn(format!("hold timer became {}", hx(other))),
            }
        },
    );
    r.t(m("CF-10", G_CFG, "Amd1: QUERY INSTANCE CAPABILITIES / DETECTION RANGE / SENSITIVITY", "303 Amd1 0x29, 0x2A, 0x2B"), |e| {
        e.dtr(0, 3)?;
        let ext = e.qdev(0x47)?;
        let c = e.qi(0x29)?;
        let dr = e.qi(0x2A)?;
        let se = e.qi(0x2B)?;
        match (ext, c) {
            (Some(0x09), Some(v)) => pass(format!("capabilities 0x{v:02X}, detection range {}, sensitivity {}", hx(dr), hx(se))),
            (Some(0x09), None) => fail("Extended version 0x09 (Amd1) but QUERY INSTANCE CAPABILITIES (0x29) gives no answer."),
            (_, None) => info("303 ed1 device: Amd1 commands not required (0x29–0x2B are reserved and stay silent)"),
            (_, Some(v)) => warn(format!("303 ed1 device answers 0x29 with 0x{v:02X}; in ed1 this opcode is reserved")),
        }
    });
    r.t(
        m(
            "CF-11",
            G_CFG,
            "Instance status answers (QUERY INSTANCE STATUS)",
            "103 0x83",
        ),
        |e| {
            let v = e.qi(0x83)?;
            match v {
                Some(s) => info(format!(
                    "0x{s:02X} (bit0 inputValue valid? bit1 instanceActive, see 103 Table)"
                )),
                None => fail("No answer"),
            }
        },
    );

    // ---------------------------------------------------- Reserved commands
    r.t(
        m(
            "RV-01",
            G_RSV,
            "Reserved device commands are ignored (quick sample)",
            "103 reserved commands; DiiA 6.x",
        ),
        |e| {
            e.reset()?;
            let mut base = e.fingerprint()?;
            let mut bad = vec![];
            for op in reserved_opcodes(false) {
                e.stop_check()?;
                e.cfg(DEVICE, op)?;
                if let Some(v) = e.qdev(op)? {
                    bad.push(format!("0x{op:02X} answered 0x{v:02X}"));
                }
                if let Some(d) = e.diff(&base)? {
                    bad.push(format!("0x{op:02X} changed {d}"));
                    base = e.fingerprint()?;
                }
                if bad.len() > 8 {
                    break;
                }
            }
            verdict(
                bad.is_empty(),
                "No answer and no state change",
                bad.join("; "),
            )
        },
    );
    r.t(
        m(
            "RV-02",
            G_RSV,
            "Reserved device commands: every opcode in the reserved ranges",
            "103 reserved commands; DiiA 6.x",
        )
        .slow(),
        |e| {
            e.reset()?;
            let mut base = e.fingerprint()?;
            let mut bad = vec![];
            let ops = reserved_opcodes(true);
            for (n, op) in ops.iter().enumerate() {
                e.stop_check()?;
                e.cfg(DEVICE, *op)?;
                if let Some(v) = e.qdev(*op)? {
                    bad.push(format!("0x{op:02X} answered 0x{v:02X}"));
                }
                if n % 8 == 7 || n + 1 == ops.len() {
                    if let Some(d) = e.diff(&base)? {
                        bad.push(format!(
                            "changed in 0x{:02X}…0x{op:02X}: {d}",
                            ops[n.saturating_sub(7)]
                        ));
                        base = e.fingerprint()?;
                    }
                }
                if bad.len() > 8 {
                    break;
                }
            }
            verdict(
                bad.is_empty(),
                format!("{} opcodes, no answer, no state change", ops.len()),
                bad.join("; "),
            )
        },
    );
    r.t(
        m(
            "RV-03",
            G_RSV,
            "Reserved special commands are ignored (sampled)",
            "103 reserved special commands",
        )
        .iso(),
        |e| {
            e.reset()?;
            let mut base = e.fingerprint()?;
            let mut bad = vec![];
            for &(a, lo, hi) in RESERVED_SPECIAL {
                for b in [lo, lo + (hi - lo) / 2, hi] {
                    e.stop_check()?;
                    for c in [0u8, 1, 0x55, 0xFF] {
                        e.bus()
                            .send(24, (a as u32) << 16 | (b as u32) << 8 | c as u32, false)?;
                        e.bus()
                            .send(24, (a as u32) << 16 | (b as u32) << 8 | c as u32, true)?;
                    }
                    if let Some(d) = e.diff(&base)? {
                        bad.push(format!("0x{a:02X}{b:02X}xx changed {d}"));
                        base = e.fingerprint()?;
                    }
                }
                if bad.len() > 6 {
                    break;
                }
            }
            verdict(bad.is_empty(), "No state change", bad.join("; "))
        },
    );
    r.t(
        m(
            "RV-04",
            G_RSV,
            "Reserved special commands: wider sweep (full DiiA sweep takes hours)",
            "103 reserved special commands",
        )
        .iso()
        .slow(),
        |e| {
            // Send every frame of the sweep, then compare the state once.
            // Only if something changed is the list bisected (each half
            // replayed after a RESET) down to the frame responsible. DTRs
            // start from unusual values so a reserved frame acting like a
            // DTR write is unlikely to leave them unchanged.
            let mut frames: Vec<u32> = vec![];
            for &(a, lo, hi) in RESERVED_SPECIAL {
                for b in (lo..=hi).step_by(17).chain([hi]) {
                    for c in [OPCODE_BYTES[0], OPCODE_BYTES[4], OPCODE_BYTES[9]] {
                        frames.push((a as u32) << 16 | (b as u32) << 8 | c as u32);
                    }
                }
            }
            fn prepare(e: &mut Env) -> Result<Vec<(&'static str, Option<u8>)>> {
                e.reset()?;
                e.dtr(0, 0x5A)?;
                e.dtr(1, 0xA5)?;
                e.dtr(2, 0x3C)?;
                e.fingerprint()
            }
            fn changed(e: &mut Env, list: &[u32]) -> Result<Option<String>> {
                let base = prepare(e)?;
                for &v in list {
                    e.stop_check()?;
                    e.bus().send(24, v, true)?;
                }
                e.diff(&base)
            }
            let n = frames.len();
            let Some(first) = changed(e, &frames)? else {
                return pass(format!("{n} frames, no state change"));
            };
            let mut list = &frames[..];
            let mut what = first;
            while list.len() > 1 {
                let (a, b) = list.split_at(list.len() / 2);
                if let Some(d) = changed(e, a)? {
                    list = a;
                    what = d;
                } else if let Some(d) = changed(e, b)? {
                    list = b;
                    what = d;
                } else {
                    let (x, y) = (list[0], list[list.len() - 1]);
                    e.reset()?;
                    return fail(format!(
                        "state changed ({what}) only by a combination of frames 0x{x:06X}…0x{y:06X}"
                    ));
                }
            }
            e.reset()?;
            fail(format!("0x{:06X} (sent twice) changed {what}", list[0]))
        },
    );

    // ------------------------------------------------------------ Frame size
    fn frame_test(e: &mut Env, bits: u8, value: u32, label: &str) -> Result<Out> {
        e.dtr(0, 0)?;
        let base = e.fingerprint()?;
        let ans = e.bus().query(bits, value)?;
        e.bus().send(bits, value, true)?;
        e.wait(100)?;
        let mut p = vec![];
        if ans.value().is_some() {
            p.push(format!("answered the {label} frame"));
        }
        if let Some(d) = e.diff(&base)? {
            p.push(format!("changed {d}"));
        }
        verdict(p.is_empty(), "Ignored", p.join("; "))
    }
    r.t(
        m(
            "FS-01",
            G_FRM,
            "16-bit frame is ignored (gear-style QUERY / DTR0)",
            "101 frame size; DiiA frame-size test",
        ),
        |e| {
            let a = e.addr();
            let r1 = frame_test(e, 16, (a as u32) << 8 | 0x90, "16-bit QUERY STATUS")?;
            if r1.0 != Status::Pass {
                return Ok(r1);
            }
            frame_test(e, 16, 0xA3 << 8 | 0x5A, "16-bit DTR0")
        },
    );
    r.t(
        m("FS-02", G_FRM, "20-bit frame is ignored", "101 frame size"),
        |e| {
            let a = e.addr();
            frame_test(
                e,
                20,
                ((a as u32) << 12) | ((DEVICE as u32) << 4) | 0x6,
                "20-bit",
            )
        },
    );
    r.t(
        m("FS-03", G_FRM, "32-bit frame is ignored", "101 frame size"),
        |e| {
            let a = e.addr();
            frame_test(
                e,
                32,
                (a as u32) << 24 | (DEVICE as u32) << 16 | 0x36 << 8,
                "32-bit",
            )
        },
    );

    // ------------------------------------------------------------ Addressing
    r.t(
        m(
            "AD-01",
            G_ADR,
            "INITIALISE needs two frames; one frame is ignored",
            "103 INITIALISE",
        ),
        |e| {
            if e.o.address == 0xFD {
                return info("Not run for an unaddressed device");
            }
            e.sp(0x00, 0, false)?;
            e.sp(0x01, e.short_arg(), false)?;
            e.wait(150)?;
            e.search(0xFF_FFFF)?;
            let hit = e.sp_q(0x03, 0)?;
            e.sp(0x00, 0, false)?;
            verdict(
                !hit,
                "Single INITIALISE ignored",
                "Device took part in COMPARE after a single INITIALISE frame",
            )
        },
    );
    r.t(m("AD-02", G_ADR, "INITIALISE(own address): device answers COMPARE", "103 Table 25"), |e| {
        if e.o.address == 0xFD {
            return info("Not run for an unaddressed device");
        }
        e.sp(0x00, 0, false)?;
        e.sp(0x01, e.short_arg(), true)?;
        e.search(0xFF_FFFF)?;
        let hit = e.sp_q(0x03, 0)?;
        e.sp(0x00, 0, false)?;
        verdict(hit, "Answered COMPARE (searchAddress 0xFFFFFF)", "No answer. INITIALISE with its own short address must select it. Note that firmware matching only (address<<1|1) fails here.")
    });
    r.t(
        m(
            "AD-03",
            G_ADR,
            "INITIALISE(other address): device stays silent",
            "103 Table 25",
        )
        .iso(),
        |e| {
            let other = if e.o.address == 0xFD {
                0
            } else {
                (e.o.address + 1) & 0x3F
            };
            e.sp(0x00, 0, false)?;
            e.sp(0x01, other, true)?;
            e.search(0xFF_FFFF)?;
            let hit = e.sp_q(0x03, 0)?;
            e.sp(0x00, 0, false)?;
            verdict(
                !hit,
                "No answer",
                format!("Device answered COMPARE after INITIALISE({other})"),
            )
        },
    );
    r.t(
        m(
            "AD-04",
            G_ADR,
            "INITIALISE(0x7F): only unaddressed devices respond",
            "103 Table 25",
        )
        .iso(),
        |e| {
            e.sp(0x00, 0, false)?;
            e.sp(0x01, 0x7F, true)?;
            e.search(0xFF_FFFF)?;
            let hit = e.sp_q(0x03, 0)?;
            e.sp(0x00, 0, false)?;
            let unaddr = e.o.address == 0xFD;
            verdict(
                hit == unaddr,
                if unaddr {
                    "Unaddressed device answered"
                } else {
                    "Addressed device stayed silent"
                },
                format!("COMPARE answered: {hit} (expected {unaddr})"),
            )
        },
    );
    r.t(
        m(
            "AD-05",
            G_ADR,
            "INITIALISE(0xFF): all devices respond",
            "103 Table 25",
        )
        .iso(),
        |e| {
            e.sp(0x00, 0, false)?;
            e.sp(0x01, 0xFF, true)?;
            e.search(0xFF_FFFF)?;
            let hit = e.sp_q(0x03, 0)?;
            e.sp(0x00, 0, false)?;
            verdict(
                hit,
                "Answered COMPARE",
                "No answer to COMPARE after INITIALISE(0xFF)",
            )
        },
    );
    r.t(
        m(
            "AD-06",
            G_ADR,
            "RANDOMISE produces randomAddress in 0..0xFFFFFE",
            "103 RANDOMISE",
        )
        .iso(),
        |e| {
            let init = if e.o.address == 0xFD {
                0xFF
            } else {
                e.short_arg()
            };
            e.sp(0x01, init, true)?;
            e.sp(0x02, 0, true)?;
            let a = e.random_address()?;
            e.sp(0x00, 0, false)?;
            match a {
                Some(v) if v <= 0xFF_FFFE => pass(format!("0x{v:06X}")),
                Some(v) => fail(format!(
                    "0x{v:06X} (0xFFFFFF is not allowed after RANDOMISE)"
                )),
                None => fail("randomAddress not readable"),
            }
        },
    );
    r.t(
        m(
            "AD-07",
            G_ADR,
            "COMPARE binary search finds exactly the randomAddress",
            "103 COMPARE / SEARCHADDR",
        )
        .iso(),
        |e| {
            let init = if e.o.address == 0xFD {
                0xFF
            } else {
                e.short_arg()
            };
            e.sp(0x01, init, true)?;
            e.sp(0x02, 0, true)?;
            let rd = e.random_address()?;
            let (found, steps) = e.find_random_steps()?;
            if rd.is_some() && rd == found {
                e.sp(0x00, 0, false)?;
                return pass(format!("0x{:06X}", found.unwrap_or(0)));
            }
            let mut why = format!(
                "QUERY RANDOM ADDRESS {:?}, search found {:?}",
                rd.map(|x| format!("0x{x:06X}")),
                found.map(|x| format!("0x{x:06X}"))
            );
            // COMPARE must answer YES exactly when randomAddress <= search
            // address. Name the first step that broke that, then repeat it
            // to see whether the miss was a one-off.
            if let Some(r) = rd {
                if let Some((i, &(mid, got))) = steps
                    .iter()
                    .enumerate()
                    .find(|(_, &(mid, got))| got != (r <= mid))
                {
                    let mut again = vec![];
                    for _ in 0..3 {
                        e.search(mid)?;
                        again.push(if e.sp_q(0x03, 0)? { "YES" } else { "none" });
                    }
                    why += &format!(
                        ". Step {} of {}: SEARCHADDR 0x{mid:06X}, COMPARE gave {} (expected {}). Repeated 3 times: {}",
                        i + 1,
                        steps.len(),
                        if got { "YES" } else { "no answer" },
                        if r <= mid { "YES" } else { "no answer" },
                        again.join(", ")
                    );
                }
            }
            e.sp(0x00, 0, false)?;
            fail(why)
        },
    );
    r.t(
        m(
            "AD-08",
            G_ADR,
            "WITHDRAW removes the device from COMPARE",
            "103 WITHDRAW",
        )
        .iso(),
        |e| {
            let init = if e.o.address == 0xFD {
                0xFF
            } else {
                e.short_arg()
            };
            e.sp(0x01, init, true)?;
            e.sp(0x02, 0, true)?;
            let Some(found) = e.find_random()? else {
                e.sp(0x00, 0, false)?;
                return fail("Device did not respond to COMPARE");
            };
            e.search(found)?;
            e.sp(0x04, 0, false)?;
            e.search(0xFF_FFFF)?;
            let still = e.sp_q(0x03, 0)?;
            e.sp(0x00, 0, false)?;
            verdict(
                !still,
                "Silent after WITHDRAW",
                "Still answers COMPARE after WITHDRAW",
            )
        },
    );
    r.t(
        m(
            "AD-09",
            G_ADR,
            "PROGRAM / VERIFY / QUERY SHORT ADDRESS (same address, non-destructive)",
            "103 PROGRAM SHORT ADDRESS",
        )
        .iso(),
        |e| {
            if e.o.address == 0xFD {
                return info("Not run for an unaddressed device (would assign an address)");
            }
            e.sp(0x01, e.short_arg(), true)?;
            e.sp(0x02, 0, true)?;
            let Some(found) = e.find_random()? else {
                e.sp(0x00, 0, false)?;
                return fail("Device did not respond to COMPARE");
            };
            e.search(found)?;
            let q = e.bus().query(24, dev::special(0x0A, 0))?.value();
            e.sp(0x08, e.short_arg(), false)?;
            let v = e.sp_q(0x09, e.short_arg())?;
            let wrong = e.sp_q(0x09, (e.short_arg() + 1) & 0x3F)?;
            e.sp(0x00, 0, false)?;
            let ok = q == Some(e.short_arg()) && v && !wrong;
            verdict(
                ok,
                "QUERY SHORT ADDRESS and VERIFY consistent",
                format!(
                    "QUERY SHORT ADDRESS {}, VERIFY(own) {v}, VERIFY(other) {wrong}",
                    hx(q)
                ),
            )
        },
    );

    // --------------------------------------------------------- Randomisation
    r.t(
        m(
            "RN-01",
            G_RND,
            "RANDOMISE: range, duplicates, NIST frequency / block / runs",
            "DiiA 7.12; NIST SP 800-22",
        )
        .iso()
        .slow(),
        |e| {
            let n = e.o.random_samples.clamp(50, 1000) as usize;
            let init = if e.o.address == 0xFD {
                0xFF
            } else {
                e.short_arg()
            };
            e.sp(0x01, init, true)?;
            let mut vals = Vec::with_capacity(n);
            for i in 0..n {
                e.stop_check()?;
                e.sp(0x02, 0, true)?;
                match e.random_address()? {
                    Some(v) => vals.push(v),
                    None => {
                        e.sp(0x00, 0, false)?;
                        return fail(format!("randomAddress not readable at sample {i}"));
                    }
                }
                if i % 20 == 0 {
                    (e.ctx.progress)(Progress {
                        phase: "compliance".into(),
                        message: format!("Randomisation sample {i}/{n}"),
                        fraction: 0.5,
                    });
                }
            }
            e.sp(0x00, 0, false)?;
            e.random_values = vals.clone();
            let oor = vals.iter().filter(|&&v| v > 0xFF_FFFE).count();
            let mut sorted = vals.clone();
            sorted.sort_unstable();
            sorted.dedup();
            let dups = vals.len() - sorted.len();
            let (pf, pb, pr) = nist_p_values(&vals);
            let mut p = vec![];
            if oor > 0 {
                p.push(format!("{oor} value(s) above 0xFFFFFE"));
            }
            if dups > 3 {
                p.push(format!(
                    "{dups} duplicates (expected ≈{:.2})",
                    (n * n) as f64 / 2.0 / 16_777_216.0
                ));
            }
            for (name, pv) in [("frequency", pf), ("block frequency", pb), ("runs", pr)] {
                if pv < 0.01 {
                    p.push(format!("NIST {name} p={pv:.4} (< 0.01)"));
                }
            }
            let text = format!(
                "{n} samples; p: frequency {pf:.3}, block {pb:.3}, runs {pr:.3}; duplicates {dups}"
            );
            if p.is_empty() {
                if n < 400 {
                    warn(format!(
                        "{text}. DiiA uses 400 samples; this is only an early check."
                    ))
                } else {
                    pass(text)
                }
            } else {
                fail(format!("{text}. {}", p.join("; ")))
            }
        },
    );

    // ------------------------------------------------- 303 behaviour checks
    r.t(
        m(
            "OC-01",
            G_303,
            "Instance type 3 queries answer (deadtime, report, hold)",
            "303 queries 0x2C–0x2E",
        ),
        |e| {
            let v = [e.qi(0x2C)?, e.qi(0x2D)?, e.qi(0x2E)?];
            let missing: Vec<&str> = ["deadtime", "hold", "report"]
                .iter()
                .zip(v.iter())
                .filter(|(_, x)| x.is_none())
                .map(|(n, _)| *n)
                .collect();
            verdict(
                missing.is_empty(),
                format!(
                    "deadtime {}, hold {}, report {}",
                    hx(v[0]),
                    hx(v[1]),
                    hx(v[2])
                ),
                format!("No answer for: {}", missing.join(", ")),
            )
        },
    );
    r.t(m("OC-02", G_303, "QUERY CATCHING MOVEMENT is not YES on a presence sensor", "303 0x2F"), |e| {
        let v = e.qi(0x2F)?;
        match v {
            None => pass("No answer / NO"),
            Some(_) => warn("Answers YES: movement-sensor behaviour. Presence sensors report presence only."),
        }
    });

    ev_suite(r);
    scope_suite(r);

    // ------------------------------------------------- Bench checklist
    r.manual(
        m("MN-01", G_MAN, "Bus polarity independence", "101 §8"),
        "Connect the sensor with both polarities. It must work in both.",
    );
    r.manual(
        m(
            "MN-02",
            G_MAN,
            "Receive thresholds and voltage range (9.5–22.5 V, 11.5 V high)",
            "101 §8",
        ),
        "Test with a variable DALI supply and a signal generator, ProbitLab2 or a scope.",
    );
    r.manual(
        m(
            "MN-03",
            G_MAN,
            "Current draw ≤ declared, overshoot ≤ 22.5 nC",
            "101 §8; 103 §8",
        ),
        "Measure bus current in idle and transmitting, plus transmit charge, on the bench.",
    );
    r.manual(m("MN-04", G_MAN, "Transmit timing: half-bit 400–433.3 µs, double 800–866.7 µs, rise/fall 3–25 µs", "101 §8 (multi-master)"), "Set a scope address to measure the sensor's answer frames (SC-04..06). Sensor-originated event frames still need a capture of a real event (wave at the sensor, trigger on the falling edge).");
    r.manual(
        m(
            "MN-05",
            G_MAN,
            "Receive tolerance and bus-fault recovery (40 ms interruptions)",
            "101 §8; DiiA timing tests",
        ),
        "Needs a frame generator with controlled edge timing (ProbitLab2).",
    );
    r.manual(
        m(
            "MN-06",
            G_MAN,
            "Receiver ready ≤ 450 ms after power-up (1.2 s if bus-powered)",
            "103 start-up",
        ),
        "Power-cycle the bus and send QUERY DEVICE STATUS repeatedly; note the first answer time.",
    );
    r.manual(m("MN-07", G_MAN, "Settings survive a power cycle (event filter, priority, scheme, groups, short address), saved ≤ 30 s", "103 persistence"), "Change settings, wait 30 s, cut bus power, then re-run RS-09 … RS-12 style reads without RESET.");
    r.manual(
        m(
            "MN-08",
            G_MAN,
            "Power-cycle notification (events after power-up when enabled)",
            "103 powerCycleNotification",
        ),
        "Enable it (command 0x1F), power-cycle, and watch the Monitor for the power-cycle event.",
    );
    r.manual(m("MN-09", G_MAN, "Events: occupied / vacant event, repeat, priority, deadtime, report timer behaviour", "303 state machine (presence)"), "Walk in front of the sensor and watch the Monitor: occupied event on entry, repeat every tReport while occupied, vacant event when the area is empty.");
    r.manual(m("MN-10", G_MAN, "IDENTIFY DEVICE visible indication", "103 IDENTIFY"), "Send IDENTIFY DEVICE from the Devices tab; the sensor must show an indication (e.g. LED), and stop after 10 s or on the next command.");
    r.manual(
        m(
            "MN-11",
            G_MAN,
            "63-bit (oversize) frame is ignored",
            "DiiA frame-size test",
        ),
        "The USB interface cannot generate a 63-bit frame; use ProbitLab2.",
    );
    r.manual(m("MN-12", G_MAN, "Product data: unique GTIN, hardware/firmware version, datasheet and DiiA submission form", "DiiA product submission guide"), "Process item, not a bus test.");

    // Last: needs the operator to unplug and replug the device.
    power_cycle_suite(r);
}

#[cfg(all(test, unix))]
mod qcs_tests {
    use super::*;

    /// A stand-in `ssh` on PATH that prints test_link-style output for each key.
    fn fake_ssh() {
        static ONCE: std::sync::Once = std::sync::Once::new();
        ONCE.call_once(|| {
            let dir =
                std::env::temp_dir().join(format!("daliscope-fake-ssh-{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            let f = dir.join("ssh");
            // The last argument is the remote command: printf '<keys>' | test_link.
            std::fs::write(
                &f,
                r#"#!/bin/sh
for a; do last="$a"; done
case "$last" in
*systemctl*) echo inactive ;;
*"'9\\n'"*) echo '   ACK  OCCUPANCY (seq 1) after 3 ms, 1 attempt(s)'; echo '   FAIL VACANCY' ;;
*) n=$(printf '%s' "$last" | grep -o '[0-9wx]\\n' | wc -l)
   i=0; while [ $i -lt $n ]; do echo '>    ACK  T (seq 1)'; i=$((i+1)); done ;;
esac
"#,
            )
            .unwrap();
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&f, std::fs::Permissions::from_mode(0o755)).unwrap();
            let path = format!(
                "{}:{}",
                dir.display(),
                std::env::var("PATH").unwrap_or_default()
            );
            // Test-only, set once before any ssh is spawned.
            std::env::set_var("PATH", path);
        });
    }

    fn opts() -> Options {
        Options {
            qcs: "root@qcs".into(),
            ..Options::default()
        }
    }

    #[test]
    fn counts_acks() {
        fake_ssh();
        assert_eq!(
            qcs_triggers(&opts(), &['1', '2'], &AtomicBool::new(false)),
            Ok(2)
        );
        assert_eq!(
            qcs_shell(
                "root@qcs",
                "systemctl is-active emsensord",
                &AtomicBool::new(false)
            )
            .unwrap()
            .trim(),
            "inactive"
        );
    }

    #[test]
    fn fail_line_is_an_error() {
        fake_ssh();
        assert!(qcs_triggers(&opts(), &['9'], &AtomicBool::new(false)).is_err());
    }

    #[test]
    fn only_selects_by_prefix() {
        let mut o = Options::default();
        assert!(o.selects("RS-04"));
        o.only = "ev, pc-0".into();
        assert!(o.selects("EV-01") && o.selects("PC-03"));
        assert!(!o.selects("RS-04") && !o.selects("SC-01"));
    }

    #[test]
    fn parses_device_frames_only() {
        let mk = |dir, bits, raw: &str| crate::monitor::BusRecord {
            seq: 0,
            host_ms: 10.0,
            bus_us: Some(5_000),
            delta_ms: None,
            dir,
            bits,
            raw: raw.into(),
            family: String::new(),
            target: String::new(),
            command: String::new(),
            detail: String::new(),
            error: false,
            frame_id: None,
            iface: String::new(),
        };
        let f = bus_frame(&mk(crate::monitor::Dir::Rx, 24, "86 80 02")).unwrap();
        assert_eq!(f.value, 0x868002);
        assert_eq!(f.t_ms, 5.0);
        assert!(bus_frame(&mk(crate::monitor::Dir::Tx, 24, "86 80 02")).is_none());
        assert!(bus_frame(&mk(crate::monitor::Dir::Rx, 16, "FF 00")).is_none());
    }
}
