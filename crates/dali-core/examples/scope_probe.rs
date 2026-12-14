//! Check a Siglent scope against Daliscope's SCPI sequence without any DALI hardware.
//!
//!   cargo run -p dali-core --example scope_probe -- 192.168.107.125
//!
//! Probe on CH1 across the DALI bus. It configures CH1, arms a single falling-edge
//! trigger, waits up to 30 s (send any DALI frame, e.g. from the Monitor tab), then
//! prints the levels, frame decode and bit timing. Paste the output back if a
//! number looks wrong.
use dali_core::scope;
use std::time::Duration;

fn main() {
    let addr = std::env::args()
        .nth(1)
        .expect("usage: scope_probe <scope-ip | mock>");
    let mut s = scope::open(&addr).expect("connect");
    println!("IDN: {}", s.query("*IDN?").unwrap());
    if let Err(e) = scope::configure(s.as_mut()) {
        println!("configure failed: {e}");
        println!("--- trigger-level experiment (does the scope ever change the level?) ---");
        for v in [0.0, 1.0, 2.0, 5.0, 8.0, 12.0, -2.0] {
            let _ = s.cmd(&format!("C1:TRLV {v}V"));
            std::thread::sleep(Duration::from_millis(400));
            println!(
                "set {v:>5} V -> {}",
                s.query("C1:TRLV?").unwrap_or_default()
            );
        }
        for q in ["CMR?", "DDR?", "EXR?", "*ESR?", "TRMD?", "TRCP?", "TRPA?"] {
            println!(
                "{q:8} -> {}",
                s.query(q).unwrap_or_else(|e| format!("error: {e}"))
            );
        }
        for q in [
            "C1:TRLV?", "TRSE?", "C1:TRSL?", "C1:ATTN?", "C1:VDIV?", "C1:OFST?", "C1:CPL?",
        ] {
            println!(
                "{q:10} -> {}",
                s.query(q).unwrap_or_else(|e| format!("error: {e}"))
            );
        }
        return;
    }
    for q in [
        "C1:TRLV?", "TRSE?", "C1:TRSL?", "C1:ATTN?", "C1:VDIV?", "C1:OFST?", "C1:CPL?", "TDIV?",
        "TRDL?", "SARA?", "SANU? C1", "TRMD?", "SAST?",
    ] {
        println!(
            "{q:10} -> {}",
            s.query(q).unwrap_or_else(|e| format!("error: {e}"))
        );
    }
    scope::arm(s.as_mut()).expect("arm");
    println!("armed; waiting for a falling edge above/below 8 V on CH1 (up to 30 s)...");
    if !scope::wait_done(s.as_mut(), Duration::from_secs(30)).unwrap() {
        println!("no trigger");
        return;
    }
    let w = scope::fetch(s.as_mut()).expect("fetch");
    println!(
        "{} samples, dt {:.1} ns, t0 {:.3} ms",
        w.v.len(),
        w.dt * 1e9,
        w.t0 * 1e3
    );
    match scope::analyse(&w) {
        Err(e) => println!("analysis: {e}"),
        Ok(a) => {
            println!(
                "levels: high {:.2} V, low {:.2} V, peak {:.2} V",
                a.high, a.low, a.peak
            );
            for (i, f) in a.frames.iter().enumerate() {
                println!(
                    "frame {i}: start {:.3} ms, {} bits, value 0x{:X}, Te {:.1} us, short {:.1}-{:.1} us, long {:.1}-{:.1} us, rise {:?} us, fall {:?} us",
                    f.t_start * 1e3, f.bits, f.value, f.te_us, f.short_us.0, f.short_us.1, f.long_us.0, f.long_us.1,
                    f.rise_us.iter().map(|x| (x * 10.0).round() / 10.0).collect::<Vec<_>>(),
                    f.fall_us.iter().map(|x| (x * 10.0).round() / 10.0).collect::<Vec<_>>()
                );
            }
        }
    }
}
