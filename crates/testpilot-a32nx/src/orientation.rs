//! Shared pitch/bank repositioning and readback, using aeronautical signs.
//!
//! A32NX ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d negates simulator pitch
//! and bank in navigation/adirs.rs. a320_systems_wasm/src/lib.rs requests degrees
//! and degree per second. MSFS 2020 documents these SimVars as settable.

use std::ops::Deref;

use testpilot_core::error::InitialisationError;
use testpilot_core::simulator::SimulatorAdapter;

use crate::configuration::read_simvar;

/// Simulator pitch angle, with the opposite sign to aeronautical pitch.
pub(super) const PITCH: &str = "A:PLANE PITCH DEGREES";
/// Simulator pitch rate, with the opposite sign to nose-up rotation.
pub(super) const PITCH_RATE: &str = "A:ROTATION VELOCITY BODY X";
/// Simulator bank angle, with the opposite sign to right bank.
pub(super) const BANK: &str = "A:PLANE BANK DEGREES";
/// Simulator roll rate, with the opposite sign to right roll.
pub(super) const ROLL_RATE: &str = "A:ROTATION VELOCITY BODY Z";
/// Inclusive repositioning tolerance in degrees.
pub(super) const ANGLE_TOLERANCE: f64 = 0.5;
/// Inclusive repositioning rate tolerance in degrees per second.
pub(super) const RATE_TOLERANCE: f64 = 0.1;

/// Pitch seed and observations using the A32NX pitch interfaces.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct A32nxPitch {
    /// Shared orientation configured for pitch repositioning.
    orientation: Orientation,
}

impl A32nxPitch {
    /// Validates the requested pitch and captures angle and pitch rate.
    pub(super) fn new(
        simulator: &mut dyn SimulatorAdapter,
        target: f64,
    ) -> Result<Self, InitialisationError> {
        if !target.is_finite() || !(-90.0..=90.0).contains(&target) {
            return Err(InitialisationError::InvalidAttitudeTarget {
                field: "pitch",
                degrees: target,
                minimum: -90.0,
                maximum: 90.0,
            });
        }
        Orientation::new(
            simulator,
            [ANGLE_TOLERANCE, RATE_TOLERANCE],
            [PITCH, PITCH_RATE],
            target,
        )
        .map(|orientation| Self { orientation })
    }
}

impl Deref for A32nxPitch {
    type Target = Orientation;

    fn deref(&self) -> &Self::Target {
        &self.orientation
    }
}

/// Validated roll target and observations using the A32NX bank interfaces.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct A32nxRoll {
    /// Shared orientation configured for roll repositioning.
    orientation: Orientation,
}

impl A32nxRoll {
    /// Validates the requested roll and captures bank and roll rate.
    pub(super) fn new(
        simulator: &mut dyn SimulatorAdapter,
        target: f64,
    ) -> Result<Self, InitialisationError> {
        if !target.is_finite() || !(-180.0..=180.0).contains(&target) {
            return Err(InitialisationError::InvalidAttitudeTarget {
                field: "roll",
                degrees: target,
                minimum: -180.0,
                maximum: 180.0,
            });
        }
        Orientation::new(
            simulator,
            [ANGLE_TOLERANCE, RATE_TOLERANCE],
            [BANK, ROLL_RATE],
            target,
        )
        .map(|orientation| Self { orientation })
    }
}

impl Deref for A32nxRoll {
    type Target = Orientation;

    fn deref(&self) -> &Self::Target {
        &self.orientation
    }
}

/// One orientation target and its pre-write angle/rate observations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Orientation {
    /// Requested angle in degrees, positive nose up or right wing down.
    pub(super) target: f64,
    /// Angle in degrees; bank is unwrapped around the target.
    pub(super) observed: f64,
    /// Angular rate in degrees per second, using the same sign as the angle.
    pub(super) rate: f64,
    /// Inclusive angle and angular-rate tolerances, respectively.
    tolerance: [f64; 2],
    /// Angle and angular-rate simulator variables, respectively.
    simvars: [&'static str; 2],
}

impl Orientation {
    /// Captures the configured angle and rate before any setup commands.
    pub(super) fn new(
        simulator: &mut dyn SimulatorAdapter,
        tolerance: [f64; 2],
        simvars: [&'static str; 2],
        target: f64,
    ) -> Result<Self, InitialisationError> {
        Ok(Self {
            target,
            observed: read_angle(simulator, simvars[0], target)?,
            rate: -read_simvar(simulator, simvars[1], "degree per second")?,
            tolerance,
            simvars,
        })
    }

    /// Confirms the target and a small angular rate using cached readback.
    pub(super) fn is_ready(&self) -> bool {
        self.observed >= self.target - self.tolerance[0]
            && self.observed <= self.target + self.tolerance[0]
            && self.rate.abs() <= self.tolerance[1]
    }

    /// Applies the requested angle and clears rotation while systems are inhibited.
    pub(super) fn submit(
        &self,
        simulator: &mut dyn SimulatorAdapter,
    ) -> Result<(), InitialisationError> {
        for (variable, value, unit) in [
            (self.simvars[0], -self.target, "degrees"),
            (self.simvars[1], 0.0, "degree per second"),
        ] {
            simulator
                .write(variable, value, Some(unit))
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }
}

/// Reads an aeronautical angle; only bank wraps across the ±180-degree boundary.
pub(super) fn read_angle(
    simulator: &mut dyn SimulatorAdapter,
    variable: &'static str,
    target: f64,
) -> Result<f64, InitialisationError> {
    let observed = -read_simvar(simulator, variable, "degrees")?;
    Ok(if variable == BANK {
        target + (observed - target + 180.0).rem_euclid(360.0) - 180.0
    } else {
        observed
    })
}
