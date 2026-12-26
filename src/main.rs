use bms_core::diagnostics::describe;
use bms_core::fault::FaultSet;
use bms_sim::{profile_by_name, run_scenario, run_scenario_with_diagnostics, scenario_by_name};

fn usage() {
    eprintln!("usage:");
    eprintln!("  bms [profile] [scenario] [steps]   run scenario, print CSV rows");
    eprintln!("  bms diag <scenario> [profile]      run scenario, print diagnostic freeze frames");
    eprintln!("  bms faults <hex-bitset>            decode a fault bitset into descriptions");
    eprintln!("  bms record [--scenario s] [--out f]  record HIL replay CSV (v1 format)");
    eprintln!("profiles:  lfp16 | liion32 | formula-hv | synthetic");
    eprintln!(
        "scenarios: discharge | charge | precharge-timeout | welded-contactor | comms-loss | cell-ov | cell-uv | overtemp | undertemp | overcurrent | charge-overcurrent | invalid | open-wire | hvil | isolation | recovery | precharge-backout"
    );
}

fn main() {
    let mut args = std::env::args().skip(1);
    let first = args.next().unwrap_or_else(|| "lfp16".to_string());

    if first == "diag" {
        let scenario_name = args.next().unwrap_or_else(|| "cell-ov".to_string());
        let profile_name = args.next().unwrap_or_else(|| "synthetic".to_string());
        let Some(profile) = profile_by_name(&profile_name) else {
            eprintln!("unknown profile: {profile_name}");
            usage();
            std::process::exit(2);
        };
        let Some(scenario) = scenario_by_name(&scenario_name) else {
            eprintln!("unknown scenario: {scenario_name}");
            usage();
            std::process::exit(2);
        };
        let (_, log) = run_scenario_with_diagnostics(profile, scenario, 200, 10);
        let frames: Vec<_> = log.frames_oldest_first().collect();
        if frames.is_empty() {
            println!("no freeze frames captured during scenario {scenario_name}");
            return;
        }
        println!("freeze frames (oldest first):");
        for frame in frames {
            println!(
                "  t={}ms dtc=0x{:02x} occurrences={} state={:?} soc={:.1}% pack={:.2}V current={:.2}A cell=[{}..{}]mV active_faults=0x{:04x}",
                frame.timestamp.raw(),
                frame.fault_code,
                frame.occurrence_count,
                frame.state,
                frame.soc.raw() as f32 / 1000.0,
                frame.pack_voltage.raw() as f32 / 1000.0,
                frame.current.raw() as f32 / 1000.0,
                frame.min_cell.raw(),
                frame.max_cell.raw(),
                frame.active_faults.0,
            );
        }
        return;
    }

    if first == "record" {
        let mut scenario_name = "discharge".to_string();
        let mut out_path = "frames.csv".to_string();
        let mut rest = args.peekable();
        while let Some(arg) = rest.next() {
            match arg.as_str() {
                "--scenario" => {
                    if let Some(value) = rest.next() {
                        scenario_name = value;
                    }
                }
                "--out" => {
                    if let Some(value) = rest.next() {
                        out_path = value;
                    }
                }
                other => {
                    if !other.starts_with("--") {
                        scenario_name = other.to_string();
                    }
                }
            }
        }
        let Some(scenario) = scenario_by_name(&scenario_name) else {
            eprintln!("unknown scenario: {scenario_name}");
            usage();
            std::process::exit(2);
        };
        let frames =
            bms_sim::record_scenario(profile_by_name("synthetic").unwrap(), scenario, 200, 10);
        let csv = bms_sim::format_timeline(&frames);
        std::fs::write(&out_path, &csv).expect("write replay csv");
        println!(
            "recorded {} frames for scenario {} into {}",
            frames.len(),
            scenario_name,
            out_path
        );
        return;
    }

    if first == "faults" {
        let Some(hex) = args.next() else {
            eprintln!("missing fault bitset, e.g. bms faults 0x21");
            usage();
            std::process::exit(2);
        };
        let value = u32::from_str_radix(hex.trim_start_matches("0x"), 16)
            .or_else(|_| hex.parse::<u32>())
            .unwrap_or_else(|_| {
                eprintln!("cannot parse bitset: {hex}");
                std::process::exit(2);
            });
        let set = FaultSet(value);
        if set.is_empty() {
            println!("no faults set");
            return;
        }
        for kind in set.iter_kinds() {
            println!(
                "0x{:02x} [{:?}] {}",
                bms_core::diagnostics::dtc_code(kind),
                bms_core::fault::severity(kind),
                describe(kind),
            );
        }
        return;
    }

    let profile_name = first;
    let scenario_name = args.next().unwrap_or_else(|| "discharge".to_string());
    let steps = args
        .next()
        .and_then(|value| value.parse::<usize>().ok())
        .unwrap_or(200);

    let Some(profile) = profile_by_name(&profile_name) else {
        eprintln!("unknown profile: {profile_name}");
        usage();
        std::process::exit(2);
    };
    let Some(scenario) = scenario_by_name(&scenario_name) else {
        eprintln!("unknown scenario: {scenario_name}");
        usage();
        std::process::exit(2);
    };

    println!(
        "time_ms,state,soc_pct,pack_v,link_v,current_a,min_cell_mv,max_cell_mv,faults,negative,precharge,main,balancing,ccl_a,dcl_a"
    );
    for row in run_scenario(profile, scenario, steps, 10) {
        println!(
            "{},{:?},{:.3},{:.3},{:.3},{:.3},{},{},0x{:04x},{},{},{},{},{:.3},{:.3}",
            row.time_ms,
            row.state,
            row.soc_percent,
            row.pack_voltage,
            row.link_voltage,
            row.current_a,
            row.min_cell_mv,
            row.max_cell_mv,
            row.faults,
            row.contactors.0 as u8,
            row.contactors.1 as u8,
            row.contactors.2 as u8,
            row.balancing_count,
            row.ccl_a,
            row.dcl_a,
        );
        if let Some((code, occurrence, status)) = row.dtc {
            // Sparse diagnostic broadcasts are printed as comment lines so
            // CSV consumers can ignore anything starting with '#'.
            println!(
                "# dtc t={}ms code=0x{:04x} occurrence={} status=0x{:02x}",
                row.time_ms, code, occurrence, status
            );
        }
    }
}
