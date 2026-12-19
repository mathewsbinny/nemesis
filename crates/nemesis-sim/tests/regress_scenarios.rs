//! The scripted scenario suite as tests (round NM-AAA-5): one test per scenario, so a control run (a fix disabled by
//! its patch in `regress/controls/`) names the scenario that catches it. A scenario guarding a fixed bug must pass
//! every check; an open bug's scenario must still run and measure (its checks are the bar its round must reach).

use nemesis_sim::harness::Status;
use nemesis_sim::scenarios;

fn check(id: &str) {
    let o = scenarios::run(id).unwrap_or_else(|| panic!("no scenario {id}"));
    assert!(!o.checks.is_empty(), "{id} asserts nothing");
    assert!(!o.rounds.is_empty(), "{id} recorded no round");
    if o.status == Status::Fixed {
        assert!(o.pass(), "{id} failed:\n{}", o.failures());
    } else {
        eprintln!("{id} (open): pass={}\n{}", o.pass(), o.failures());
    }
}

macro_rules! scenario_tests {
    ($($name:ident),* $(,)?) => {
        $(
            #[test]
            fn $name() {
                check(stringify!($name));
            }
        )*

        #[test]
        fn every_scenario_has_a_test() {
            let mut listed = vec![$(stringify!($name)),*];
            listed.sort_unstable();
            let mut all: Vec<&str> = scenarios::all().iter().map(|(n, _)| *n).collect();
            all.sort_unstable();
            assert_eq!(listed, all);
        }
    };
}

scenario_tests!(
    stuck_tank_bails_out,
    stuck_tank_under_fire,
    tank_turns_by_its_hull,
    tank_steered_by_the_aim,
    idle_pilot_seated_by_the_host,
    far_objective_ride,
    refused_seat_walks_on,
    low_ceiling_mcom,
    thin_wall_stand_point,
    mcom_claimed_from_upstairs,
    rush_stall_islet_mcom,
    destruction_at_scale,
    quiet_walk_keeps_its_aim,
    seated_gunner_sweeps,
    defended_mcom,
    conquest_neutral_flags,
);
