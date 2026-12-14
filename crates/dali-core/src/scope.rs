//! Oscilloscope support: SCPI over TCP for Siglent SDS1000X-E scopes, plus a
//! DALI waveform analyser (levels, edge times, Manchester decode, bit timing).
//!
//! The analyser is pure (works on a [`Waveform`]), so it is tested offline with
//! synthetic DALI waveforms ([`synth`]). [`MockScope`] replays such waveforms
//! through the same [`Instrument`] interface, which also gives a "mock" scope
//! address for trying the Compliance tab without hardware.
//!
//! Commands follow Siglent's SDS1000X-E programming guide (legacy `C1:WF? DAT2`
//! style: 8-bit samples, `volts = code * vdiv/25 - offset`). The scope does the
//! sampling; this module only configures a single-shot falling-edge trigger on
//! channel 1 and reads the memory back.

use crate::dongle::{DongleError, Result};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::{Duration, Instant};

fn err(s: impl Into<String>) -> DongleError {
    DongleError::Other(s.into())
}

// ---------------------------------------------------------------------------
// Instrument access
// ---------------------------------------------------------------------------

pub trait Instrument: Send {
    fn cmd(&mut self, c: &str) -> Result<()>;
    fn query(&mut self, c: &str) -> Result<String>;
    /// Send a query whose reply carries an IEEE 488.2 binary block (`#9nnnnnnnnn<data>`).
    fn query_block(&mut self, c: &str) -> Result<Vec<u8>>;
    /// Called after each bus transaction (used by the mock to build matching waveforms).
    fn on_transaction(&mut self, _forward: u32, _answer: Option<u8>) {}
}

pub struct Scope {
    s: TcpStream,
}

impl Scope {
    /// `addr` is `host` or `host:port` (default port 5025).
    pub fn connect(addr: &str) -> Result<Self> {
        let a = if addr.contains(':') {
            addr.to_string()
        } else {
            format!("{addr}:5025")
        };
        let sa = a
            .to_socket_addrs()
            .map_err(|e| err(format!("scope address {a}: {e}")))?
            .next()
            .ok_or_else(|| err(format!("scope address {a}: no result")))?;
        let s = TcpStream::connect_timeout(&sa, Duration::from_secs(3))
            .map_err(|e| err(format!("cannot connect to scope {a}: {e}")))?;
        s.set_nodelay(true).ok();
        s.set_read_timeout(Some(Duration::from_secs(10))).ok();
        s.set_write_timeout(Some(Duration::from_secs(5))).ok();
        Ok(Self { s })
    }

    fn read_line(&mut self) -> Result<String> {
        let mut out = vec![];
        let mut b = [0u8; 1];
        loop {
            match self.s.read(&mut b) {
                Ok(0) => return Err(err("scope closed the connection")),
                Ok(_) => {
                    if b[0] == b'\n' {
                        break;
                    }
                    out.push(b[0]);
                }
                Err(e) => return Err(err(format!("scope read: {e}"))),
            }
        }
        Ok(String::from_utf8_lossy(&out).trim().to_string())
    }
}

impl Instrument for Scope {
    fn cmd(&mut self, c: &str) -> Result<()> {
        self.s
            .write_all(format!("{c}\n").as_bytes())
            .map_err(|e| err(format!("scope write: {e}")))
    }
    fn query(&mut self, c: &str) -> Result<String> {
        self.cmd(c)?;
        self.read_line()
    }
    fn query_block(&mut self, c: &str) -> Result<Vec<u8>> {
        self.cmd(c)?;
        // Skip the text head ("C1:WF DAT2,") up to '#'.
        let mut b = [0u8; 1];
        let mut guard = 0;
        loop {
            self.s
                .read_exact(&mut b)
                .map_err(|e| err(format!("scope read: {e}")))?;
            if b[0] == b'#' {
                break;
            }
            guard += 1;
            if guard > 64 {
                return Err(err("scope reply has no binary block"));
            }
        }
        self.s
            .read_exact(&mut b)
            .map_err(|e| err(format!("scope read: {e}")))?;
        let nd = (b[0] as char)
            .to_digit(10)
            .ok_or_else(|| err("bad block header"))? as usize;
        let mut len = vec![0u8; nd];
        self.s
            .read_exact(&mut len)
            .map_err(|e| err(format!("scope read: {e}")))?;
        let n: usize = String::from_utf8_lossy(&len)
            .parse()
            .map_err(|_| err("bad block length"))?;
        if n > 64_000_000 {
            return Err(err("block too large"));
        }
        let mut data = vec![0u8; n];
        self.s
            .read_exact(&mut data)
            .map_err(|e| err(format!("scope read: {e}")))?;
        // Trailing 0x0A 0x0A, if the scope sends them.
        self.s
            .set_read_timeout(Some(Duration::from_millis(60)))
            .ok();
        let mut tail = [0u8; 2];
        let _ = self.s.read(&mut tail);
        self.s.set_read_timeout(Some(Duration::from_secs(10))).ok();
        Ok(data)
    }
}

/// Connect to a real scope, or to the built-in mock (`mock`, `mock-bad`).
pub fn open(addr: &str) -> Result<Box<dyn Instrument>> {
    match addr.trim() {
        "mock" => Ok(Box::new(MockScope::new(true))),
        "mock-bad" => Ok(Box::new(MockScope::new(false))),
        a => Ok(Box::new(Scope::connect(a)?)),
    }
}

/// Parse "C1:VDIV 5.00E+00V", "SARA 2.00E+08Sa/s", "TDIV 5.00E-03S", "1.0MSa/s" ...
pub fn parse_num(s: &str) -> Option<f64> {
    let t = s.trim();
    let t = t.rsplit(|c: char| c == ' ' || c == ',').next().unwrap_or(t);
    let t = t.rsplit(':').next().unwrap_or(t);
    let end = t
        .char_indices()
        .find(|&(i, c)| {
            !(c.is_ascii_digit()
                || c == '.'
                || c == '+'
                || c == '-'
                || ((c == 'e' || c == 'E') && i > 0))
        })
        .map(|(i, _)| i)
        .unwrap_or(t.len());
    let v: f64 = t[..end].parse().ok()?;
    let rest = &t[end..];
    let mult = match rest.chars().next() {
        Some('G') => 1e9,
        Some('M') if rest.contains("Sa") || rest.contains("Hz") => 1e6,
        Some('k') | Some('K') => 1e3,
        Some('m') => 1e-3,
        Some('u') | Some('U') => 1e-6,
        Some('n') | Some('N') => 1e-9,
        _ => 1.0,
    };
    Some(v * mult)
}

// ---------------------------------------------------------------------------
// Capture
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct Waveform {
    /// Time of the first sample relative to the trigger (s).
    pub t0: f64,
    /// Sample interval (s).
    pub dt: f64,
    pub v: Vec<f32>,
}

/// Configure channel 1 for DALI: 5 V/div, DC 1 MΩ, 5 ms/div (70 ms window, trigger
/// in the middle so a whole forward + backward frame fits), 14 Mpts, single falling
/// edge trigger at 8 V.
pub fn configure(i: &mut dyn Instrument) -> Result<()> {
    for c in [
        "C2:TRA OFF",
        "C1:TRA ON",
        "C1:CPL D1M",
        "C1:VDIV 5V",
        "C1:OFST 0V",
        "TDIV 5MS",
        "TRDL 0S",
        "MSIZ 14M",
        "TRSE EDGE,SR,C1,HT,OFF",
        "C1:TRSL NEG",
        "WFSU SP,1,NP,0,FP,0",
    ] {
        i.cmd(c)?;
        std::thread::sleep(Duration::from_millis(if c.starts_with("TRSE") {
            250
        } else {
            60
        }));
    }
    set_trigger_level(i, 8.0)?;
    Ok(())
}

/// Set the CH1 trigger level (in bus volts) and verify it by reading it back.
/// Siglent scopes take the level in *input* volts and report it multiplied by the
/// probe attenuation (a 10x probe: sending 0.8 reads back 8 V), so the value sent
/// is `volts / attenuation`. Falls back to unscaled variants if the readback disagrees.
pub fn set_trigger_level(i: &mut dyn Instrument, volts: f64) -> Result<f64> {
    let attn = parse_num(&i.query("C1:ATTN?")?)
        .filter(|a| *a >= 0.1 && *a <= 10000.0)
        .unwrap_or(1.0);
    let scaled = volts / attn;
    let variants = [
        format!("C1:TRLV {scaled}V"),
        format!("C1:TRLV {scaled}"),
        format!("C1:TRLV {volts}V"),
        format!("C1:TRIG_LEVEL {scaled}V"),
    ];
    let mut seen = vec![];
    for v in &variants {
        i.cmd(v)?;
        std::thread::sleep(Duration::from_millis(200));
        let r = i.query("C1:TRLV?")?;
        match parse_num(&r) {
            Some(x) if (x - volts).abs() < 0.6 => return Ok(x),
            _ => seen.push(format!("'{v}' -> '{r}'")),
        }
    }
    Err(err(format!(
        "scope would not take trigger level {volts} V: {}",
        seen.join("; ")
    )))
}

pub fn arm(i: &mut dyn Instrument) -> Result<()> {
    i.cmd("TRMD SINGLE")?;
    let t0 = Instant::now();
    // Wait until the scope says it is waiting for a trigger.
    while t0.elapsed() < Duration::from_millis(1500) {
        let s = i.query("SAST?")?.to_ascii_lowercase();
        if s.contains("ready") || s.contains("arm") || s.contains("wait") {
            return Ok(());
        }
        if s.contains("stop") && t0.elapsed() > Duration::from_millis(300) {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    std::thread::sleep(Duration::from_millis(200));
    Ok(())
}

/// Wait for the single acquisition to finish (scope status "Stop").
pub fn wait_done(i: &mut dyn Instrument, timeout: Duration) -> Result<bool> {
    let t0 = Instant::now();
    while t0.elapsed() < timeout {
        let s = i.query("SAST?")?.to_ascii_lowercase();
        if s.contains("stop") {
            return Ok(true);
        }
        std::thread::sleep(Duration::from_millis(60));
    }
    Ok(false)
}

pub fn fetch(i: &mut dyn Instrument) -> Result<Waveform> {
    let vdiv = parse_num(&i.query("C1:VDIV?")?).ok_or_else(|| err("cannot read vdiv"))?;
    let ofst = parse_num(&i.query("C1:OFST?")?).unwrap_or(0.0);
    let tdiv = parse_num(&i.query("TDIV?")?).ok_or_else(|| err("cannot read tdiv"))?;
    let trdl = parse_num(&i.query("TRDL?")?).unwrap_or(0.0);
    let data = i.query_block("C1:WF? DAT2")?;
    if data.len() < 1000 {
        return Err(err(format!("scope returned only {} samples", data.len())));
    }
    let sara = parse_num(&i.query("SARA?")?)
        .filter(|s| *s > 0.0)
        .unwrap_or(data.len() as f64 / (tdiv * 14.0));
    let gain = vdiv / 25.0;
    // Two's-complement 8-bit codes.
    let v: Vec<f32> = data
        .iter()
        .map(|&b| ((b as i8) as f64 * gain - ofst) as f32)
        .collect();
    Ok(Waveform {
        t0: trdl - tdiv * 7.0,
        dt: 1.0 / sara,
        v,
    })
}

// ---------------------------------------------------------------------------
// Analysis
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct FrameInfo {
    /// Time of the start bit's falling edge (s, scope time).
    pub t_start: f64,
    /// End of the second stop bit (s).
    pub t_end: f64,
    /// Data bits (without the start bit) and their value.
    pub bits: u32,
    pub value: u32,
    /// Half-bit time Te derived from the short intervals (µs).
    pub te_us: f64,
    /// Min/max edge-to-edge interval classified as half-bit / full-bit (µs).
    pub short_us: (f64, f64),
    pub long_us: (f64, f64),
    pub n_short: usize,
    pub n_long: usize,
    /// Min/max half-bit intervals split by level: low phases (after a
    /// falling edge) and high phases (after a rising edge), in µs.
    pub low_us: (f64, f64),
    pub high_us: (f64, f64),
    /// 10–90 % transition times (µs).
    pub rise_us: Vec<f64>,
    pub fall_us: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct Analysis {
    pub high: f32,
    pub low: f32,
    pub peak: f32,
    /// Voltage at which edges are timed: 8.0 V per IEC 62386-101 8.1.1 and
    /// 8.3.1 when the bus swings across it, otherwise the 50 % level.
    pub timing_level: f32,
    pub frames: Vec<FrameInfo>,
}

fn median(v: &mut Vec<f64>) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[v.len() / 2]
}

pub fn analyse(w: &Waveform) -> std::result::Result<Analysis, String> {
    let n = w.v.len();
    if n < 1000 {
        return Err("waveform too short".into());
    }
    let step = (n / 20000).max(1);
    let mut s: Vec<f32> = w.v.iter().step_by(step).copied().collect();
    s.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let p = |q: f64| s[((s.len() - 1) as f64 * q) as usize];
    let (lo, hi) = (p(0.01), p(0.99));
    if hi - lo < 3.0 {
        return Err(format!("no DALI activity: signal swing is only {:.1} V (check probe, trigger and that the bus is powered)", hi - lo));
    }
    let mid = (lo + hi) / 2.0;
    let med = |f: &dyn Fn(f32) -> bool| {
        let x: Vec<f32> = s.iter().copied().filter(|v| f(*v)).collect();
        x[x.len() / 2]
    };
    let high = med(&|v| v > mid);
    let low = med(&|v| v <= mid);
    let peak = w.v.iter().copied().fold(f32::MIN, f32::max);
    let d = high - low;
    let (l10, l50, l90) = (low + 0.1 * d, low + 0.5 * d, low + 0.9 * d);
    // 101: "the timing is measured at a level of 8,0 V".
    let tl = if low + 0.5 < 8.0 && high - 0.5 > 8.0 {
        8.0
    } else {
        l50
    };
    let (hy_lo, hy_hi) = (low + 0.4 * d, low + 0.6 * d);
    let span = ((300e-6 / w.dt) as usize).max(4);

    // Edges: (time, rising, 10-90 time)
    let mut edges: Vec<(f64, bool, f64)> = vec![];
    let mut high_state = w.v[0] > l50;
    let mut i = 0;
    while i < n {
        let x = w.v[i];
        if high_state && x < hy_lo {
            let mut a = i;
            while a > 0 && i - a < span && w.v[a] < l90 {
                a -= 1;
            }
            let mut b = i;
            while b + 1 < n && b - i < span && w.v[b] > l10 {
                b += 1;
            }
            let mut m = a;
            while m < b && w.v[m] > tl {
                m += 1;
            }
            edges.push((w.t0 + m as f64 * w.dt, false, (b - a) as f64 * w.dt));
            high_state = false;
            i = b.max(i + 1);
        } else if !high_state && x > hy_hi {
            let mut a = i;
            while a > 0 && i - a < span && w.v[a] > l10 {
                a -= 1;
            }
            let mut b = i;
            while b + 1 < n && b - i < span && w.v[b] < l90 {
                b += 1;
            }
            let mut m = a;
            while m < b && w.v[m] < tl {
                m += 1;
            }
            edges.push((w.t0 + m as f64 * w.dt, true, (b - a) as f64 * w.dt));
            high_state = true;
            i = b.max(i + 1);
        } else {
            i += 1;
        }
    }

    // Group edges into frames (gap > 1.2 ms = idle).
    let mut groups: Vec<Vec<(f64, bool, f64)>> = vec![];
    for e in edges {
        match groups.last_mut() {
            Some(g) if e.0 - g.last().unwrap().0 <= 1.2e-3 => g.push(e),
            _ => groups.push(vec![e]),
        }
    }
    let mut frames = vec![];
    for g in groups.iter().filter(|g| g.len() >= 3 && !g[0].1) {
        let iv: Vec<f64> = g.windows(2).map(|p| p[1].0 - p[0].0).collect();
        let mut shorts: Vec<f64> = iv.iter().copied().filter(|x| *x < 0.625e-3).collect();
        let longs: Vec<f64> = iv.iter().copied().filter(|x| *x >= 0.625e-3).collect();
        if shorts.is_empty() {
            continue;
        }
        let mm = |v: &[f64]| {
            (
                v.iter().cloned().fold(f64::MAX, f64::min) * 1e6,
                v.iter().cloned().fold(0.0, f64::max) * 1e6,
            )
        };
        // Short intervals by phase: after a falling edge the bus is low.
        let phase = |low_phase: bool| -> (f64, f64) {
            let v: Vec<f64> = g
                .windows(2)
                .filter(|p| p[0].1 != low_phase && p[1].0 - p[0].0 < 0.625e-3)
                .map(|p| p[1].0 - p[0].0)
                .collect();
            if v.is_empty() {
                (0.0, 0.0)
            } else {
                mm(&v)
            }
        };
        let (low_us, high_us) = (phase(true), phase(false));
        let (short_us, long_us) = (
            mm(&shorts),
            if longs.is_empty() {
                (0.0, 0.0)
            } else {
                mm(&longs)
            },
        );
        let te = median(&mut shorts);
        let t_bit = 2.0 * te;
        let t0 = g[0].0;
        // Manchester decode on the mid-bit edges, re-synchronising on every
        // edge so a transmitter whose bit period differs from 2 × the median
        // half-bit (or asymmetric high/low halves) does not drift out of the
        // bit cells. Rising mid-bit edge = 1, falling = 0.
        let mut mid = t0 + te;
        let mut cells = 0u32;
        let mut value = 0u32;
        let mut start_ok = false;
        let mut last_mid = mid;
        loop {
            let win = 0.3 * t_bit;
            let Some(e) = g
                .iter()
                .filter(|e| (e.0 - mid).abs() <= win)
                .min_by(|a, b| (a.0 - mid).abs().partial_cmp(&(b.0 - mid).abs()).unwrap())
            else {
                break;
            };
            if cells == 0 {
                start_ok = e.1;
            } else {
                value = (value << 1) | e.1 as u32;
            }
            cells += 1;
            last_mid = e.0;
            mid = e.0 + t_bit;
            if cells > 40 {
                break;
            }
        }
        if !start_ok || cells < 2 || cells > 40 {
            continue;
        }
        frames.push(FrameInfo {
            t_start: t0,
            t_end: last_mid + 0.5 * t_bit + 2.0 * t_bit,
            bits: cells - 1,
            value,
            te_us: te * 1e6,
            short_us,
            long_us,
            n_short: shorts.len(),
            n_long: longs.len(),
            low_us,
            high_us,
            rise_us: g.iter().filter(|e| e.1).map(|e| e.2 * 1e6).collect(),
            fall_us: g.iter().filter(|e| !e.1).map(|e| e.2 * 1e6).collect(),
        });
    }
    Ok(Analysis {
        high,
        low,
        peak,
        timing_level: tl,
        frames,
    })
}

// ---------------------------------------------------------------------------
// Synthetic waveforms and the mock scope
// ---------------------------------------------------------------------------

pub struct Synth {
    pub fs: f64,
    pub window_s: f64,
    pub trigger_at_s: f64,
    pub high: f32,
    pub low: f32,
    pub te_us: f64,
    /// 10–90 % transition time (µs).
    pub rise_us: f64,
    /// (start time in s from the start of the window, data bits, value)
    pub frames: Vec<(f64, u32, u32)>,
    /// Rising edges are delayed by this much (µs): low halves get longer,
    /// high halves shorter, like a real transmitter seen at the 50 % level.
    pub low_stretch_us: f64,
}

/// Build an ideal Manchester DALI waveform (idle high, bit 1 = low then high).
pub fn synth(sp: &Synth) -> Waveform {
    let n = (sp.window_s * sp.fs) as usize;
    let te = sp.te_us * 1e-6;
    let ramp = sp.rise_us * 1e-6 / 0.8;
    // (time of mid-crossing, new level high?)
    let mut ev: Vec<(f64, bool)> = vec![];
    for &(t0, bits, value) in &sp.frames {
        let mut halves: Vec<bool> = vec![false, true]; // start bit
        for k in (0..bits).rev() {
            if (value >> k) & 1 == 1 {
                halves.extend([false, true]);
            } else {
                halves.extend([true, false]);
            }
        }
        halves.extend([true; 4]); // stop bits
        let mut prev = true;
        for (i, h) in halves.iter().enumerate() {
            if *h != prev {
                let d = if *h { sp.low_stretch_us * 1e-6 } else { 0.0 };
                ev.push((t0 + i as f64 * te + d, *h));
                prev = *h;
            }
        }
    }
    let mut v = Vec::with_capacity(n);
    let mut k = 0usize;
    let (hi, lo) = (sp.high, sp.low);
    for i in 0..n {
        let t = i as f64 / sp.fs;
        while k + 1 < ev.len() && ev[k + 1].0 - ramp / 2.0 <= t {
            k += 1;
        }
        let (level_now, level_prev, tc) = if ev.is_empty() || ev[k].0 - ramp / 2.0 > t {
            (true, true, 0.0)
        } else {
            let prev = if k == 0 { true } else { ev[k - 1].1 };
            (ev[k].1, prev, ev[k].0)
        };
        let f = if ramp > 0.0 {
            ((t - (tc - ramp / 2.0)) / ramp).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let a = if level_prev { hi } else { lo };
        let b = if level_now { hi } else { lo };
        v.push(a + (b - a) * f as f32);
    }
    Waveform {
        t0: -sp.trigger_at_s,
        dt: 1.0 / sp.fs,
        v,
    }
}

/// A scope that "captures" a synthetic forward frame plus the DUT's answer.
pub struct MockScope {
    compliant: bool,
    forward: u32,
    answer: Option<u8>,
}

impl MockScope {
    pub fn new(compliant: bool) -> Self {
        Self {
            compliant,
            forward: 0x01FE30,
            answer: Some(0x44),
        }
    }
    fn waveform(&self) -> Waveform {
        let te = if self.compliant { 416.7 } else { 452.0 };
        let rise = if self.compliant { 9.0 } else { 31.0 };
        let fwd_len = (1.0 + 24.0 + 2.0) * 2.0 * 416.7e-6;
        let mut frames = vec![(0.035, 24u32, self.forward)];
        if let Some(a) = self.answer {
            frames.push((
                0.035
                    + fwd_len
                    + 5.0 * 416.7e-6 * if self.compliant { 1.0 } else { 0.4 }
                    + 4.0 * 416.7e-6,
                8,
                a as u32,
            ));
        }
        synth(&Synth {
            fs: 20e6,
            window_s: 0.07,
            trigger_at_s: 0.035,
            high: 16.0,
            low: 0.0,
            te_us: te,
            rise_us: rise,
            frames,
            low_stretch_us: 0.0,
        })
    }
}

impl Instrument for MockScope {
    fn cmd(&mut self, _c: &str) -> Result<()> {
        Ok(())
    }
    fn query(&mut self, c: &str) -> Result<String> {
        Ok(match c {
            "*IDN?" => "Siglent Technologies,MOCK-SCOPE,0,0.0".into(),
            "SAST?" => "SAST Stop".into(),
            "C1:VDIV?" => "C1:VDIV 5.00E+00V".into(),
            "C1:OFST?" => "C1:OFST 0.00E+00V".into(),
            "TDIV?" => "TDIV 5.00E-03S".into(),
            "TRDL?" => "TRDL 0.00E+00S".into(),
            "C1:TRLV?" => "C1:TRLV 8.00E+00V".into(),
            "SARA?" => "SARA 2.00E+07Sa/s".into(),
            _ => String::new(),
        })
    }
    fn query_block(&mut self, _c: &str) -> Result<Vec<u8>> {
        let w = self.waveform();
        Ok(w.v
            .iter()
            .map(|&v| ((v as f64 * 25.0 / 5.0).round().clamp(-127.0, 127.0) as i8) as u8)
            .collect())
    }
    fn on_transaction(&mut self, forward: u32, answer: Option<u8>) {
        self.forward = forward;
        self.answer = answer;
    }
}
