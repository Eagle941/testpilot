#![allow(clippy::panic, reason = "Test assertions for the fake simulator")]
//! A host simulator with queued observations and a record of SDK operations.
use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use testpilot_core::{AdapterError, Simulator};

use crate::air_data::{AIRSPEED_MACH, CALIBRATED_AIRSPEED, TRUE_AIRSPEED};
use crate::altitude::{PLANE_ALTITUDE, PRESSURE_ALTITUDE};
use crate::flaps::MOVEMENT_VARIABLES;
use crate::flight_path::VERTICAL_SPEED;
use crate::landing_gear::{GEAR_VARIABLES, SIM_ON_GROUND};
use crate::orientation::{BANK, PITCH, PITCH_RATE, ROLL_RATE};
use crate::overrides::DEVELOPER_STATE;

#[derive(Debug, Clone, PartialEq)]
pub enum Operation {
    ReadString(String),
    Write {
        variable: String,
        value: f64,
    },
    Read {
        variable: String,
        unit: Option<String>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Failure {
    SimulationTime,
    Write(String),
    Read(String),
}

#[derive(Debug)]
pub struct FakeSimulator {
    pub time: Duration,
    pub reads: HashMap<String, VecDeque<f64>>,
    pub operations: Vec<Operation>,
    pub write_units: Vec<(String, Option<String>)>,
    /// Standard atmosphere response for tests without explicit TAS or Mach samples.
    sea_level_tas: Option<f64>,
    pub failures: Vec<Failure>,
    pub string_reads: VecDeque<Result<String, AdapterError>>,
}

impl FakeSimulator {
    pub fn new(time: Duration) -> Self {
        Self {
            time,
            reads: HashMap::from([
                (DEVELOPER_STATE.to_owned(), VecDeque::from([0.0])),
                (CALIBRATED_AIRSPEED.to_owned(), VecDeque::from([0.0; 64])),
                (AIRSPEED_MACH.to_owned(), VecDeque::from([0.0; 64])),
            ]),
            operations: Vec::new(),
            write_units: Vec::new(),
            sea_level_tas: None,
            failures: Vec::new(),
            string_reads: VecDeque::new(),
        }
    }

    pub fn queue_reads(&mut self, variable: &str, values: impl IntoIterator<Item = f64>) {
        self.reads
            .entry(variable.to_owned())
            .or_default()
            .extend(values);
    }

    pub fn clear_operations(&mut self) {
        self.operations.clear();
        self.write_units.clear();
    }

    /// Replace queued readings when a test drives a particular frame.
    pub fn set_reads(&mut self, variable: &str, values: impl IntoIterator<Item = f64>) {
        self.reads
            .insert(variable.to_owned(), values.into_iter().collect());
    }

    pub fn writes_to(&self, expected: &str) -> bool {
        self.operations
            .iter()
            .any(|op| matches!(op, Operation::Write { variable, .. } if variable == expected))
    }
}

impl Simulator for FakeSimulator {
    fn validate_wind(&self, wind: [f32; 3]) -> Result<(), AdapterError> {
        assert_eq!(wind, [0.0; 3], "aircraft tests only expect wind cleanup");
        Ok(())
    }

    fn write_wind(&mut self, wind: [f32; 3]) -> Result<(), AdapterError> {
        self.validate_wind(wind)
    }

    fn read_string(&mut self, variable: &str) -> Result<String, AdapterError> {
        self.operations
            .push(Operation::ReadString(variable.to_owned()));
        self.string_reads.pop_front().unwrap_or_else(|| {
            Err(AdapterError::ReadFailed {
                variable: variable.to_owned(),
            })
        })
    }

    fn simulation_time(&self) -> Result<Duration, AdapterError> {
        if self.failures.contains(&Failure::SimulationTime) {
            return Err(AdapterError::SimulationTimeUnavailable);
        }
        Ok(self.time)
    }

    fn write(
        &mut self,
        variable: &str,
        value: f64,
        unit: Option<&str>,
    ) -> Result<(), AdapterError> {
        self.operations.push(Operation::Write {
            variable: variable.to_owned(),
            value,
        });
        self.write_units
            .push((variable.to_owned(), unit.map(ToOwned::to_owned)));
        if self
            .failures
            .iter()
            .any(|failure| matches!(failure, Failure::Write(name) if name == variable))
        {
            return Err(AdapterError::WriteFailed {
                variable: variable.to_owned(),
                value,
            });
        }
        if self.sea_level_tas.is_some() && variable == TRUE_AIRSPEED {
            self.sea_level_tas = Some(value);
        }
        Ok(())
    }

    fn read(&mut self, variable: &str, unit: Option<&str>) -> Result<f64, AdapterError> {
        self.operations.push(Operation::Read {
            variable: variable.to_owned(),
            unit: unit.map(ToOwned::to_owned),
        });
        if variable.starts_with("L:") && !self.reads.contains_key(variable) {
            return Err(AdapterError::MissingLocalVariable {
                variable: variable.to_owned(),
            });
        }
        if self
            .failures
            .iter()
            .any(|failure| matches!(failure, Failure::Read(name) if name == variable))
        {
            return Err(AdapterError::ReadFailed {
                variable: variable.to_owned(),
            });
        }
        let value = match self.reads.get_mut(variable) {
            Some(samples) => samples.pop_front(),
            None => self.sea_level_tas.and_then(|tas| match variable {
                TRUE_AIRSPEED => Some(tas),
                AIRSPEED_MACH => Some(tas / 661.4786),
                "A:AMBIENT PRESSURE" => Some(1013.25),
                "A:AMBIENT TEMPERATURE" => Some(15.0),
                _ => None,
            }),
        }
        .ok_or_else(|| AdapterError::ReadFailed {
            variable: variable.to_owned(),
        })?;
        if !value.is_finite() {
            return Err(AdapterError::NonFiniteRead {
                variable: variable.to_owned(),
                value,
            });
        }
        Ok(value)
    }
}

/// Simulator seconds used in host tests.
pub fn duration(seconds: f64) -> Duration {
    Duration::try_from_secs_f64(seconds)
        .unwrap_or_else(|error| panic!("invalid test duration: {error}"))
}

pub fn write_operations(simulator: &FakeSimulator) -> Vec<Operation> {
    simulator
        .operations
        .iter()
        .filter(|op| matches!(op, Operation::Write { .. }))
        .cloned()
        .collect()
}

/// Packs a discrete payload using A32NX's native numeric f32 transport.
pub fn packed(word: u32, status: u64) -> f64 {
    (u64::from((word as f32).to_bits()) | (status << 32)) as f64
}

/// Complete downlocked gear with doors closed and selection acknowledged.
pub const DOWN: u32 = (1 << 28) | (0b111 << 22);

pub fn last_write(simulator: &FakeSimulator, expected: &str) -> f64 {
    simulator
        .operations
        .iter()
        .rev()
        .find_map(|op| match op {
            Operation::Write { variable, value } if variable == expected => Some(*value),
            _ => None,
        })
        .unwrap_or_else(|| panic!("missing write to {expected}"))
}

/// Echo the submitted stations through confirmation and start. The two
/// airframe outputs are independent samples supplied by each scenario.
pub fn payload_observations(simulator: &mut FakeSimulator, zfw: f64, zfw_cg: f64) {
    for variable in [
        "L:A32NX_WB_PER_PAX_WEIGHT",
        "L:A32NX_WB_PER_BAG_WEIGHT",
        "L:A32NX_PAX_A_DESIRED",
        "L:A32NX_PAX_B_DESIRED",
        "L:A32NX_PAX_C_DESIRED",
        "L:A32NX_PAX_D_DESIRED",
        "L:A32NX_CARGO_FWD_BAGGAGE_CONTAINER_DESIRED",
        "L:A32NX_CARGO_AFT_CONTAINER_DESIRED",
        "L:A32NX_CARGO_AFT_BAGGAGE_DESIRED",
        "L:A32NX_CARGO_AFT_BULK_LOOSE_DESIRED",
    ] {
        simulator.set_reads(variable, [last_write(simulator, variable); 2]);
    }
    simulator.set_reads("L:A32NX_AIRFRAME_ZFW_DESIRED", [zfw; 2]);
    simulator.set_reads("L:A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED", [zfw_cg; 2]);
}

/// Airborne cockpit with ready flaps and gear down.
pub fn lever_simulator() -> FakeSimulator {
    let mut simulator = FakeSimulator::new(duration(100.0));
    simulator.queue_reads(SIM_ON_GROUND, [0.0; 32]);
    for variable in MOVEMENT_VARIABLES {
        simulator.queue_reads(variable, [0.0; 16]);
    }
    for variable in GEAR_VARIABLES {
        simulator.queue_reads(variable, [packed(DOWN, 3); 16]);
    }

    simulator
}

/// Queue nominal flight observations for controller and runtime tests.
pub fn flight_observations(simulator: &mut FakeSimulator) {
    simulator.sea_level_tas = Some(240.0);
    simulator.reads.remove(AIRSPEED_MACH);
    simulator.set_reads(PRESSURE_ALTITUDE, [9500.0; 16]);
    simulator.set_reads(PLANE_ALTITUDE, [10000.0; 16]);
    simulator.set_reads(CALIBRATED_AIRSPEED, [240.0; 16]);
    simulator.set_reads(VERTICAL_SPEED, [0.0; 2048]);
    simulator.set_reads(SIM_ON_GROUND, [0.0; 2048]);
    simulator.set_reads(crate::ths::TRIM_POSITION, [4.0 * 100.0 / 17.5; 2048]);
    for variable in [PITCH, BANK, PITCH_RATE, ROLL_RATE] {
        simulator.set_reads(variable, [0.0; 2048]);
    }
}

#[cfg(test)]
use testpilot_config::{InitialisationConfig, MassBalance};

#[cfg(test)]
pub const TARGETS: InitialisationConfig = InitialisationConfig {
    mass_balance: Some(MassBalance {
        zfw: 60000.,
        gw: 65000.,
        gwcg: 25.,
    }),
    ths: None,
    flaps: None,
    landing_gear: None,
    altitude: None,
    calibrated_airspeed: None,
    longitudinal: None,
    roll: None,
};

#[cfg(test)]
pub fn flight_simulator() -> FakeSimulator {
    let mut sim = lever_simulator();
    flight_observations(&mut sim);
    sim
}
