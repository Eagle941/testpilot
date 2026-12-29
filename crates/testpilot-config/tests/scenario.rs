use std::time::Duration;
use testpilot_config::{InputError, ScenarioError, open};
const CONFIG: &str = r#"
format_version = 1
input_file = "scenario.csv"

[inject.0]
name = "sidestick_pitch_position"
variable = "K:AXIS_ELEVATOR_SET"
source_range = [-100.0, 100.0]
simulator_range = [-200.0, 200.0]

[inject.1]
name = "sidestick_roll_position"
variable = "K:AXIS_AILERONS_SET"
source_range = [-200.0, 200.0]
simulator_range = [-1.0, 1.0]

[record.0]
name = "pitch"
variable = "A:PLANE PITCH DEGREES"
unit = "radians"
"#;

const HEADER: &str = "sidestick_pitch_position.time,sidestick_pitch_position.value,sidestick_roll_position.time,sidestick_roll_position.value\n";

fn time(seconds: f64) -> Duration {
    Duration::try_from_secs_f64(seconds).unwrap()
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct SignalSummary {
    /// Logical signal name represented by the paired CSV columns.
    signal: String,
    /// Number of validated `(time, value)` samples.
    sample_count: u64,
    /// Scenario-relative time of the final sample.
    final_time: Duration,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ScenarioSummary {
    /// Latest final timestamp across all configured input series.
    duration: Duration,
    /// Per-signal summaries in configuration injection order.
    signals: Vec<SignalSummary>,
}

fn validate(body: &str) -> Result<ScenarioSummary, ScenarioError> {
    validate_scenario(CONFIG, format!("{HEADER}{body}").as_bytes())
}

fn input_files(config: &str, bytes: &[u8]) -> std::path::PathBuf {
    use std::fs;
    let directory = std::env::temp_dir().join(format!(
        "testpilot-csv-{}-{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    fs::create_dir_all(&directory).unwrap();
    fs::write(directory.join("config.toml"), config).unwrap();
    fs::write(directory.join("scenario.csv"), bytes).unwrap();
    directory
}

fn validate_scenario(config: &str, bytes: &[u8]) -> Result<ScenarioSummary, ScenarioError> {
    let directory = input_files(config, bytes);
    let result = (|| -> Result<_, InputError> {
        let files = open(directory.join("config.toml"))?;
        let mut signals = Vec::new();
        let mut duration = Duration::ZERO;
        for reader in files.scenario {
            let signal = reader.input().name.clone();
            let mut sample_count = 0;
            let mut final_time = Duration::ZERO;
            for sample in reader {
                final_time = sample?.time;
                sample_count += 1;
            }
            duration = duration.max(final_time);
            signals.push(SignalSummary {
                signal,
                sample_count,
                final_time,
            });
        }
        Ok(ScenarioSummary { duration, signals })
    })();
    std::fs::remove_dir_all(directory).unwrap();
    result.map_err(|error| match error {
        InputError::Scenario { source, .. } => source,
        e => panic!("{e}"),
    })
}

#[test]
fn validates_default_unequal_length_scenario() {
    let summary = validate_scenario(
        include_str!("../../../example/replayer_config.toml"),
        include_bytes!("../../../example/scenario.csv"),
    )
    .unwrap_or_else(|error| panic!("default scenario rejected: {error}"));

    assert_eq!(summary.duration, time(40.0));
    assert_eq!(summary.signals.len(), 5);
    assert_eq!(summary.signals[0].sample_count, 4);
    assert_eq!(summary.signals[0].final_time, time(20.0));
    for signal in &summary.signals[1..] {
        assert_eq!(signal.sample_count, 5);
        assert_eq!(signal.final_time, time(40.0));
    }
}

#[test]
fn validates_irregular_independent_series() {
    let summary = validate(
        "0,0,0,0\n\
             0.15,10,0.2,5\n\
             0.425,-5,0.7,0\n\
             0.7,0,,\n",
    )
    .unwrap_or_else(|error| panic!("valid scenario rejected: {error}"));

    assert_eq!(summary.duration, time(0.7));
    assert_eq!(summary.signals[0].sample_count, 4);
    assert_eq!(summary.signals[1].sample_count, 3);
}

#[test]
fn rejects_missing_duplicate_and_non_adjacent_headers() {
    let missing = "sidestick_pitch_position.time,other,sidestick_roll_position.time,sidestick_roll_position.value\n0,0,0,0\n";
    match validate_scenario(CONFIG, missing.as_bytes()) {
        Err(ScenarioError::MissingColumn { column, .. })
            if column == "sidestick_pitch_position.value" => {}
        unexpected => panic!("expected missing-column validation error, got: {unexpected:?}"),
    }

    let duplicate = "sidestick_pitch_position.time,sidestick_pitch_position.value,sidestick_pitch_position.value,sidestick_roll_position.time,sidestick_roll_position.value\n0,0,0,0,0\n";
    match validate_scenario(CONFIG, duplicate.as_bytes()) {
        Err(ScenarioError::DuplicateHeader { .. }) => {}
        unexpected => panic!("expected duplicate-header validation error, got: {unexpected:?}"),
    }

    let non_adjacent = "sidestick_pitch_position.time,other,sidestick_pitch_position.value,sidestick_roll_position.time,sidestick_roll_position.value\n0,0,0,0,0\n";
    match validate_scenario(CONFIG, non_adjacent.as_bytes()) {
        Err(ScenarioError::NonAdjacentColumns { .. }) => {}
        unexpected => panic!("expected non-adjacent-column validation error, got: {unexpected:?}"),
    }
}

#[test]
fn rejects_half_populated_and_sparse_pairs() {
    match validate("0,0,0,0\n0.5,,0.5,0\n") {
        Err(ScenarioError::HalfPopulatedPair { .. }) => {}
        unexpected => panic!("expected half-populated-pair validation error, got: {unexpected:?}"),
    }
    match validate("0,0,0,0\n,,0.5,0\n0.5,0,1,0\n") {
        Err(ScenarioError::SparseSeries { .. }) => {}
        unexpected => panic!("expected sparse-series validation error, got: {unexpected:?}"),
    }
}

#[test]
fn checks_the_first_timestamp_before_rounding_and_later_ones_after_rounding() {
    assert!(matches!(
        validate("0,0,1e-10,0\n"),
        Err(ScenarioError::FirstTimestampNotZero { signal, time_seconds: 1e-10, line: Some(2) })
            if signal == "sidestick_roll_position"
    ));
    assert!(matches!(
        validate("0,0,0,0\n1e-10,0,1,0\n"),
        Err(ScenarioError::NonIncreasingTime { .. })
    ));
    assert!(validate("-0.0,0,0e3,0\n1e-9,0,1,0\n").is_ok());
}

#[test]
fn rejects_invalid_timestamps() {
    for (body, predicate) in [
        ("0.1,0,0,0\n1,0,1,0\n", "first"),
        ("0,0,0,0\n0,0,1,0\n", "order"),
        ("0,0,0,0\n-1,0,1,0\n", "negative"),
        ("0,0,0,0\nNaN,0,1,0\n", "finite"),
        ("0,0,0,0\n1e30,0,1,0\n", "range"),
    ] {
        let error = validate(body).expect_err("invalid timestamp accepted");
        match predicate {
            "first" => match error {
                ScenarioError::FirstTimestampNotZero { .. } => {}
                unexpected => {
                    panic!("expected first-timestamp validation error, got: {unexpected:?}")
                }
            },
            "order" => match error {
                ScenarioError::NonIncreasingTime { .. } => {}
                unexpected => {
                    panic!("expected non-increasing-time validation error, got: {unexpected:?}")
                }
            },
            "negative" => match error {
                ScenarioError::NegativeTime { .. } => {}
                unexpected => {
                    panic!("expected negative-time validation error, got: {unexpected:?}")
                }
            },
            "finite" => match error {
                ScenarioError::NonFiniteTime { .. } => {}
                unexpected => {
                    panic!("expected non-finite-time validation error, got: {unexpected:?}")
                }
            },
            "range" => match error {
                ScenarioError::TimeOutOfRange { .. } => {}
                unexpected => {
                    panic!("expected timestamp-out-of-range validation error, got: {unexpected:?}")
                }
            },
            _ => panic!("unknown test predicate"),
        }
    }
}

#[test]
fn rejects_invalid_and_out_of_range_values() {
    match validate("0,nope,0,0\n1,0,1,0\n") {
        Err(ScenarioError::ParseNumber { .. }) => {}
        unexpected => panic!("expected parse-invalid validation error, got: {unexpected:?}"),
    }
    match validate("0,NaN,0,0\n1,0,1,0\n") {
        Err(ScenarioError::NonFiniteValue { .. }) => {}
        unexpected => panic!("expected non-finite-value validation error, got: {unexpected:?}"),
    }
    match validate("0,101,0,0\n1,0,1,0\n") {
        Err(ScenarioError::ValueOutsideSourceRange { .. }) => {}
        unexpected => {
            panic!("expected value-outside-source-range validation error, got: {unexpected:?}")
        }
    }
}

#[test]
fn inputs_without_ranges_accept_finite_values_and_reject_invalid_later_samples() {
    let config = r#"format_version = 1
input_file = "scenario.csv"
[inject.0]
name = "x"
variable = "L:CONTROL"
"#;
    let csv = format!("x.time,x.value\n0,{}\n1,{}\n", f32::MIN, f32::MAX);
    let summary = validate_scenario(config, csv.as_bytes()).unwrap();
    assert_eq!(summary.signals[0].sample_count, 2);
    for invalid in ["NaN", "inf", "-inf", "1e39"] {
        let invalid_csv = format!("{csv}2,{invalid}\n");
        assert!(matches!(
            validate_scenario(config, invalid_csv.as_bytes()),
            Err(ScenarioError::NonFiniteValue { line: Some(4), .. })
        ));
    }
    let malformed = format!("{csv}2,invalid\n");
    assert!(matches!(
        validate_scenario(config, malformed.as_bytes()),
        Err(ScenarioError::ParseNumber { line: Some(4), .. })
    ));
}

#[test]
fn samples_are_compared_at_f32_precision_before_playback() {
    assert!(validate("0,100.000001,0,-200.000001\n").is_ok());
    assert!(matches!(
        validate("0,100.00001,0,0\n"),
        Err(ScenarioError::ValueOutsideSourceRange { value, .. }) if value == 100_f32.next_up()
    ));
    for value in ["1e39", "-1e39"] {
        assert!(matches!(
            validate(&format!("0,{value},0,0\n")),
            Err(ScenarioError::NonFiniteValue { line: Some(2), .. })
        ));
    }
}

#[test]
fn each_signal_uses_its_own_inclusive_source_range_in_any_column_order() {
    let directory = input_files(
        CONFIG,
        b"sidestick_roll_position.time,sidestick_roll_position.value,sidestick_pitch_position.time,sidestick_pitch_position.value\n\
          0,-200,0,-100\n\
          1,200,1,100\n\
          2,150,2,150\n",
    );
    let mut streams = open(directory.join("config.toml"))
        .unwrap()
        .scenario
        .into_iter()
        .collect::<Vec<_>>();

    // Both signals contain 150. Only roll allows it in source units.
    for value in [-200., 200., 150.] {
        assert_eq!(streams[1].next().unwrap().unwrap().value, value);
    }
    for value in [-100., 100.] {
        assert_eq!(streams[0].next().unwrap().unwrap().value, value);
    }
    assert!(matches!(
        streams[0].next(),
        Some(Err(InputError::Scenario {
            source: ScenarioError::ValueOutsideSourceRange {
                signal, value: 150., minimum: -100., maximum: 100., line: Some(4),
            },
            ..
        })) if signal == "sidestick_pitch_position"
    ));
    drop(streams);
    std::fs::remove_dir_all(directory).unwrap();
}

#[test]
fn rejects_missing_samples() {
    for body in ["", ",,0,0\n,,1,0\n", ",,0,0\n0,5,1,0\n"] {
        assert!(matches!(
            validate(body),
            Err(ScenarioError::MissingSamples { signal }) if signal == "sidestick_pitch_position"
        ));
    }
}

#[test]
fn reports_csv_structure_errors() {
    match validate("0,0,0\n") {
        Err(ScenarioError::Csv { .. }) => {}
        unexpected => panic!("expected CSV-parse validation error, got: {unexpected:?}"),
    }
}

#[test]
fn streams_long_inputs_without_collecting_samples() {
    use std::io::{BufWriter, Write};

    let directory = input_files(CONFIG, &[]);
    let mut csv = BufWriter::new(std::fs::File::create(directory.join("scenario.csv")).unwrap());
    write!(csv, "{HEADER}").unwrap();
    for index in 0..20_000 {
        writeln!(csv, "{index},0,{index},0").unwrap();
    }
    csv.flush().unwrap();
    drop(csv);

    let files = open(directory.join("config.toml")).unwrap();
    for mut reader in files.scenario {
        for n in 0..20_000 {
            assert_eq!(reader.next().unwrap().unwrap().time, Duration::from_secs(n));
        }
        assert!(reader.next().is_none());
    }
    std::fs::remove_dir_all(directory).unwrap();
}

#[test]
fn trims_fields_without_changing_the_meaning_of_empty_pairs() {
    let summary = validate(" 0 , 1 , 0 , -1 \n  ,  , 1 , 2 \n , ,  , \n").unwrap();
    assert_eq!(summary.signals[0].sample_count, 1);
    assert_eq!(summary.signals[1].sample_count, 2);
    assert!(matches!(
        validate("0,0,0,0\n , , , \n2,2,,\n"),
        Err(ScenarioError::SparseSeries { .. })
    ));
}

#[test]
fn a_reader_reports_its_own_sparse_tail_without_advancing_other_signals() {
    let csv = format!("{HEADER}0,5,0,0\n,,1,1\n,,2,2\n3,5,3,3\n");
    let directory = input_files(CONFIG, csv.as_bytes());
    let mut streams = open(directory.join("config.toml"))
        .unwrap()
        .scenario
        .into_iter()
        .collect::<Vec<_>>();
    assert_eq!(streams[0].next().unwrap().unwrap().value, 5.);
    assert!(matches!(
        streams[0].next(),
        Some(Err(InputError::Scenario {
            path,
            source: ScenarioError::SparseSeries { signal, line: Some(5) },
        })) if signal == "sidestick_pitch_position" && path == directory.join("scenario.csv")
    ));
    assert!(streams[0].next().is_none());
    for second in 0..4 {
        assert_eq!(
            streams[1].next().unwrap().unwrap().time,
            Duration::from_secs(second)
        );
    }
    assert!(streams[1].next().is_none());
    drop(streams);
    std::fs::remove_dir_all(directory).unwrap();
}

#[test]
fn a_tail_scan_ignores_other_signals_and_rejects_either_half_of_a_pair() {
    for partial in ["2,", ",2"] {
        let csv = format!("{HEADER}0,0,0,0\n,,1,invalid\n{partial},2,2\n");
        let directory = input_files(CONFIG, csv.as_bytes());
        let mut streams = open(directory.join("config.toml"))
            .unwrap()
            .scenario
            .into_iter()
            .collect::<Vec<_>>();
        assert_eq!(streams[0].next().unwrap().unwrap().time, Duration::ZERO);
        assert!(matches!(
            streams[0].next(),
            Some(Err(InputError::Scenario {
                source: ScenarioError::HalfPopulatedPair { signal, line: Some(4) },
                ..
            })) if signal == "sidestick_pitch_position"
        ));
        assert_eq!(streams[1].next().unwrap().unwrap().time, Duration::ZERO);
        assert!(matches!(
            streams[1].next(),
            Some(Err(InputError::Scenario {
                source: ScenarioError::ParseNumber { signal, line: Some(3), .. },
                ..
            })) if signal == "sidestick_roll_position"
        ));
        drop(streams);
        std::fs::remove_dir_all(directory).unwrap();
    }
}

#[test]
fn all_empty_rows_are_allowed_only_after_the_last_sample() {
    assert!(validate("0,0,0,0\n,,,\n,,,\n").is_ok());
    assert!(matches!(
        validate("0,0,0,0\n,,,\n,,5,5\n"),
        Err(ScenarioError::SparseSeries { .. })
    ));
}
