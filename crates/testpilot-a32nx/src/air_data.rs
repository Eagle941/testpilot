//! Airspeed conversion during A32NX repositioning.
//!
//! Use the subsonic, isentropic pitot relation as in FlyByWire's MachNumber
//! (aircraft dd87418c, systems/src/shared/mod.rs). CAS and Mach correspond
//! to the same impact pressure at standard and local static pressure respectively.

use crate::{InitialisationError, configuration::read_simvar};
use testpilot_core::Simulator;

/// Wind-aware true airspeed setter and readback, in knots.
pub const TRUE_AIRSPEED: &str = "A:AIRSPEED TRUE";
/// Indication used by the A32NX ADR, in knots.
pub const CALIBRATED_AIRSPEED: &str = "A:AIRSPEED INDICATED";
/// Local Mach number shared with the gear operating limits.
pub const AIRSPEED_MACH: &str = "A:AIRSPEED MACH";
/// Local static pressure, requested in millibars (hPa).
const PRESSURE: &str = "A:AMBIENT PRESSURE";
/// Static air temperature, requested in degrees Celsius.
const TEMPERATURE: &str = "A:AMBIENT TEMPERATURE";
/// Standard sea-level speed of sound in knots.
const STANDARD_SOUND_SPEED: f64 = 661.4786;
/// Standard sea-level pressure in hPa.
const STANDARD_PRESSURE: f64 = 1013.25;

/// IAS can be negative at low ground speed with wind.
pub fn read_indicated(sim: &mut dyn Simulator) -> Result<f64, InitialisationError> {
    read_simvar(sim, CALIBRATED_AIRSPEED, "knots")
}

/// This pair is sampled together for gear operation and shared with speed setup.
pub struct Speeds {
    /// Signed IAS in knots.
    pub indicated: f64,
    /// Non-negative speed relative to the local speed of sound.
    pub mach: f64,
}

impl Speeds {
    /// Read both quantities before any commands.
    pub fn read(sim: &mut dyn Simulator) -> Result<Self, InitialisationError> {
        Ok(Self {
            indicated: read_indicated(sim)?,
            mach: read_mach(sim)?,
        })
    }
}

/// Mach must remain non-negative even when IAS is negative.
fn read_mach(sim: &mut dyn Simulator) -> Result<f64, InitialisationError> {
    let mach = read_simvar(sim, AIRSPEED_MACH, "mach")?;
    if mach < 0.0 {
        return Err(InitialisationError::InvalidReadback {
            variable: AIRSPEED_MACH,
            value: mach,
            reason: "Mach number must be non-negative",
        });
    }
    Ok(mach)
}

/// Change the pressure reference of a Mach number at fixed impact pressure.
/// log1p/expm1 preserve small velocities near the start of a ramp.
fn equivalent_mach(mach: f64, pressure_ratio: f64) -> f64 {
    let impact_ratio = (3.5 * (0.2 * mach * mach).ln_1p()).exp_m1();
    (5.0 * ((impact_ratio * pressure_ratio).ln_1p() / 3.5).exp_m1()).sqrt()
}

/// A single pre-command observation, also retained for release diagnostics.
#[derive(Debug)]
pub struct AirData {
    /// Indicated airspeed in knots, potentially biased during repositioning.
    indicated: f64,
    /// Measured true airspeed in knots.
    tas: f64,
    /// Measured local Mach number.
    mach: f64,
    /// Static pressure in hPa.
    pressure: f64,
    /// Static air temperature in degrees Celsius.
    temperature: f64,
    /// Calibrated speed inferred from Mach and pressure, in knots.
    pub calculated_cas: f64,
}

impl std::fmt::Display for AirData {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "ias={:.4} kt tas={:.4} kt mach={:.6} calculated_cas={:.4} kt pressure={:.3} hPa temperature={:.3} C",
            self.indicated,
            self.tas,
            self.mach,
            self.calculated_cas,
            self.pressure,
            self.temperature
        )
    }
}

impl AirData {
    /// Reuse any pre-command gear readings and validate before calculating demands.
    pub fn read(
        sim: &mut dyn Simulator,
        indicated: f64,
        gear_mach: Option<f64>,
    ) -> Result<Self, InitialisationError> {
        let mach = match gear_mach {
            Some(value) => value,
            None => read_mach(sim)?,
        };
        let tas = read_simvar(sim, TRUE_AIRSPEED, "knots")?;
        let pressure = read_simvar(sim, PRESSURE, "millibars")?;
        let temperature = read_simvar(sim, TEMPERATURE, "celsius")?;
        if pressure <= 0.0 {
            return Err(InitialisationError::InvalidReadback {
                variable: PRESSURE,
                value: pressure,
                reason: "static pressure must be positive",
            });
        }
        if temperature <= -273.15 {
            return Err(InitialisationError::InvalidReadback {
                variable: TEMPERATURE,
                value: temperature,
                reason: "temperature must be above absolute zero",
            });
        }
        let calculated_cas =
            STANDARD_SOUND_SPEED * equivalent_mach(mach, pressure / STANDARD_PRESSURE);
        if !calculated_cas.is_finite() {
            return Err(InitialisationError::InvalidReadback {
                variable: AIRSPEED_MACH,
                value: mach,
                reason: "Mach and static pressure produced non-finite CAS",
            });
        }
        Ok(Self {
            indicated,
            tas,
            mach,
            pressure,
            temperature,
            calculated_cas,
        })
    }

    /// Convert the current CAS setpoint to TAS in knots, including during altitude travel.
    pub fn true_airspeed(&self, cas: f64) -> Result<f64, InitialisationError> {
        let mach = equivalent_mach(
            cas / STANDARD_SOUND_SPEED,
            STANDARD_PRESSURE / self.pressure,
        );
        let tas = STANDARD_SOUND_SPEED * mach * ((self.temperature + 273.15) / 288.15).sqrt();
        if !tas.is_finite() {
            return Err(InitialisationError::InvalidTrueAirspeed {
                cas,
                pressure: self.pressure,
                temperature: self.temperature,
            });
        }
        Ok(tas)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::flight_simulator;

    #[test]
    fn standard_sea_level_preserves_airspeed_including_near_zero() {
        let mut sim = flight_simulator();
        for speed in [0.0, 1e-8, 0.5, 142.0, 287.0] {
            sim.set_reads(AIRSPEED_MACH, [speed / 661.4786]);
            let air = AirData::read(&mut sim, speed, None).unwrap();
            assert!((air.true_airspeed(speed).unwrap() - speed).abs() < 1e-12);
            assert!((air.calculated_cas - speed).abs() < 1e-12);
        }
    }

    #[test]
    fn recorded_release_conditions_and_standard_flight_level_350() {
        let mut sim = flight_simulator();
        // The measured Mach is independent of the CAS setpoint used for TAS.
        for (pressure, temperature, mach, estimated, target, tas) in [
            (547.968933, -15.8375, 0.203582, 99.27, 142.0, 181.60),
            (547.957275, -15.819855, 0.290911, 142.19, 142.0, 181.60),
            (238.42, -54.34, 0.5, 164.23, 164.23, 288.21),
        ] {
            sim.set_reads(PRESSURE, [pressure]);
            sim.set_reads(TEMPERATURE, [temperature]);
            sim.set_reads(AIRSPEED_MACH, [mach]);
            let air = AirData::read(&mut sim, 0.0, None).unwrap();
            assert!((air.calculated_cas - estimated).abs() < 0.02);
            assert!((air.true_airspeed(target).unwrap() - tas).abs() < 0.02);
        }
    }

    #[test]
    fn invalid_atmosphere_mach_and_conversion_overflow_are_rejected() {
        for (variable, value) in [
            (PRESSURE, 0.0),
            (PRESSURE, -1.0),
            (TEMPERATURE, -273.15),
            (TEMPERATURE, -300.0),
            (AIRSPEED_MACH, -0.001),
            (AIRSPEED_MACH, f64::MAX),
        ] {
            let mut sim = flight_simulator();
            sim.set_reads(variable, [value]);
            assert!(matches!(
                AirData::read(&mut sim, 142.0, None),
                Err(InitialisationError::InvalidReadback { variable: name, .. }) if name == variable
            ));
        }
        let air = AirData::read(&mut flight_simulator(), 142.0, None).unwrap();
        assert!(matches!(
            air.true_airspeed(f64::MAX),
            Err(InitialisationError::InvalidTrueAirspeed { .. })
        ));
    }
}
