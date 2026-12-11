use bms_sim::{profile_by_name, run_scenario, scenario_by_name};

fn usage() {
    eprintln!("usage: bms [profile] [scenario] [steps]");
    eprintln!("profiles:  lfp16 | liion32 | formula-hv | synthetic");
    eprintln!(
        "scenarios: discharge | charge | precharge-timeout | welded-contactor | comms-loss | cell-ov | cell-uv"
    );
}

fn main() {
    let mut args = std::env::args().skip(1);
    let profile_name = args.next().unwrap_or_else(|| "lfp16".to_string());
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
    }
}
