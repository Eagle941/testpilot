//! Effective flight conditions and readiness for one aircraft setup.
//!
//! A profile resolves the requested conditions and their approach. A phase
//! selects which controls may be used. Each frame carries only that update's
//! observations and commands between observation, submission and readback.

use std::time::Duration;

use testpilot_config::{InitialisationConfig, Longitudinal};
use testpilot_core::Simulator;

use crate::air_data::{self, Speeds};
use crate::airspeed::{self, A32nxAirspeed};
use crate::altitude::{A32nxAltitude, AltitudeReference};
use crate::equipment::Equipment;
use crate::flight_path::{
    self, A32nxFlightPath, Feedback, FlightSample, PitchApproach, PitchProbe,
};
use crate::orientation::{self, Orientation};
use crate::overrides::{AIRCRAFT_READY, Overrides};
use crate::{InitialisationError, landing_gear, ths};

/// Only altitude or IAS implies level flight. A lone roll target repositions
/// the bank without engaging automatic sidestick feedback.
#[derive(Debug)]
enum Profile {
    /// No attitude or flight commands.
    None,
    /// Bank angle in degrees.
    RollOnly(f64),
    /// Flight feedback with explicitly requested or defaulted targets.
    Controlled {
        /// Pitch or vertical speed, never both.
        longitudinal: Longitudinal,
        /// Right-wing-down degrees.
        roll: f64,
    },
}

impl Profile {
    /// Resolve implicit conditions once while preserving the original request.
    fn resolve(targets: &InitialisationConfig) -> Self {
        let longitudinal = targets.longitudinal.or_else(|| {
            (targets.altitude.is_some() || targets.calibrated_airspeed.is_some())
                .then_some(Longitudinal::VerticalSpeed(0.0))
        });
        match longitudinal {
            Some(longitudinal) => Self::Controlled {
                longitudinal,
                roll: targets.roll.unwrap_or(0.0),
            },
            None => targets.roll.map_or(Self::None, Self::RollOnly),
        }
    }

    /// The active feedback mode, absent for equipment or roll alone.
    fn longitudinal(&self) -> Option<Longitudinal> {
        match *self {
            Self::Controlled { longitudinal, .. } => Some(longitudinal),
            _ => None,
        }
    }

    /// Pitch feedback target in degrees, excluding the level pitch seed.
    fn pitch(&self) -> Option<f64> {
        match self.longitudinal() {
            Some(Longitudinal::Pitch(pitch)) => Some(pitch),
            _ => None,
        }
    }

    /// Only vertical-speed feedback uses the vertical-speed interface.
    fn vertical_speed(&self) -> Option<f64> {
        match self.longitudinal() {
            Some(Longitudinal::VerticalSpeed(speed)) => Some(speed),
            _ => None,
        }
    }

    /// Direct positioning uses level pitch until vertical-speed feedback starts.
    fn pitch_seed(&self) -> Option<f64> {
        self.longitudinal().map(|mode| match mode {
            Longitudinal::Pitch(degrees) => degrees,
            Longitudinal::VerticalSpeed(_) => 0.0,
        })
    }

    /// Effective bank target including the implicit wings-level demand.
    fn roll(&self) -> Option<f64> {
        match *self {
            Self::None => None,
            Self::RollOnly(roll) | Self::Controlled { roll, .. } => Some(roll),
        }
    }

    /// The first pitch ramp makes room for a probe. The measured approach
    /// then replaces it. Vertical speed uses a fixed time to the target.
    fn altitude_seed(&self, phase: &Phase, target: f64) -> Result<f64, InitialisationError> {
        match (self.longitudinal(), phase) {
            (_, Phase::FinalRamp(plan) | Phase::Capturing(plan, _)) => Ok(plan.seed),
            (Some(Longitudinal::Pitch(_)), _) => Ok(target + flight_path::PITCH_PROBE_CLEARANCE),
            (Some(Longitudinal::VerticalSpeed(speed)), _) => {
                A32nxFlightPath::reposition_altitude(target, speed)
            }
            (None, _) => Ok(target),
        }
    }

    /// Positive for a climb, negative for a descent and zero during the probe.
    fn direction(&self, phase: &Phase) -> f64 {
        match (self.longitudinal(), phase) {
            (_, Phase::Capturing(plan, _)) => plan.direction,
            (Some(Longitudinal::VerticalSpeed(speed)), _) if speed != 0.0 => speed.signum(),
            _ => 0.0,
        }
    }

    /// Additional travel time in seconds for a configured altitude.
    fn approach_seconds(&self) -> f64 {
        match self.longitudinal() {
            Some(Longitudinal::Pitch(_)) => flight_path::PITCH_APPROACH_ALLOWANCE,
            Some(Longitudinal::VerticalSpeed(vs)) if vs != 0.0 => {
                flight_path::ALTITUDE_LEAD_SECONDS
            }
            _ => 0.0,
        }
    }
}

/// Flight conditions still blocking playback at the end of an update.
#[derive(Debug)]
struct Pending {
    /// Reference of an unsettled playback altitude.
    altitude: Option<AltitudeReference>,
    /// The commanded speed has not finished verification.
    speed: bool,
    /// Unsettled pitch or vertical-speed profile.
    path: Option<Longitudinal>,
    /// An explicit roll request is outside its tolerance.
    roll: bool,
}

/// Flight work within the active setup stage. The setup lifecycle holds the
/// sole instance, so loading and any of these phases are mutually exclusive.
#[derive(Debug)]
pub enum Phase {
    /// Direct setters and the initial trim seed.
    Repositioning,
    /// Ordinary verification, timed from release.
    Stabilising(Duration),
    /// Measure the trend at the staging altitude.
    Measuring(PitchProbe),
    /// Re-inhibit on the following update, without another attitude sample.
    Planned {
        /// Starting point calculated from the settled altitude trend.
        approach: PitchApproach,
        /// Recheck the pre-command bank rate while natural feedback is suspended.
        bank: Option<Orientation>,
    },
    /// Reposition to the measured seed without commanding speed or trim.
    FinalRamp(PitchApproach),
    /// Approach the requested altitude with pitch feedback, timed from the second release.
    Capturing(PitchApproach, Duration),
}

impl Phase {
    /// Includes the interval between finishing the probe and re-inhibiting.
    pub fn released(&self) -> bool {
        match self {
            Self::Repositioning | Self::FinalRamp(_) => false,
            Self::Stabilising(_)
            | Self::Measuring(_)
            | Self::Planned { .. }
            | Self::Capturing(..) => true,
        }
    }
}

/// Attitude and speed commands are valid for one update only.
pub struct Frame {
    /// Simulator time shared by observations and any subsequent release.
    now: Duration,
    /// Pitch measurement and direct seed, absent for roll alone.
    pitch: Option<Orientation>,
    /// Bank angle and rate observed before any writes.
    bank: Option<Orientation>,
    /// Setter and throttle commands computed for this update.
    speed: airspeed::Command,
}

impl Frame {
    /// Only angle matters during natural flight. Positioning also checks rate.
    fn roll_ready(&self, natural_flight: bool) -> bool {
        self.bank.as_ref().is_none_or(|bank| {
            if natural_flight {
                bank.angle_ready()
            } else {
                bank.is_ready()
            }
        })
    }
}

/// Flight targets and history retained between simulator callbacks.
#[derive(Debug)]
pub struct Flight {
    /// Effective longitudinal and lateral targets.
    profile: Profile,
    /// Selected altitude datum and playback target, distinct from ramp seeds.
    altitude_target: Option<(AltitudeReference, f64)>,
    /// Target speed in knots if throttle control was requested.
    speed_target: Option<f64>,
    /// An implicit bank target is verified as part of path stability only.
    explicit_roll: bool,
    /// Persistent altitude correction and setpoint history.
    altitude: Option<A32nxAltitude>,
    /// Speed and engine response history.
    speed: Option<A32nxAirspeed>,
    /// Stick, trim, and altitude observations since the last release.
    path: Option<A32nxFlightPath>,
    /// Unmet playback conditions at the last check.
    pending: Pending,
}

impl Flight {
    /// Resolving defaults does not validate or access simulator interfaces.
    pub fn new(targets: &InitialisationConfig) -> Self {
        let altitude_target = AltitudeReference::configured(targets.altitude);
        Self {
            profile: Profile::resolve(targets),
            altitude_target,
            speed_target: targets.calibrated_airspeed,
            explicit_roll: targets.roll.is_some(),
            altitude: None,
            speed: None,
            path: None,
            // Until loading completes only explicit targets are pending.
            pending: Pending {
                altitude: altitude_target.map(|(reference, _)| reference),
                speed: targets.calibrated_airspeed.is_some(),
                path: targets.longitudinal,
                roll: targets.roll.is_some(),
            },
        }
    }

    /// Flight feedback uses the trim wheel even without a manual trim demand.
    pub fn controlled(&self) -> bool {
        self.profile.longitudinal().is_some()
    }

    /// Validate the configured axes before querying equipment interfaces.
    pub fn validate_attitude(&self) -> Result<(), InitialisationError> {
        orientation::validate(self.profile.pitch(), self.profile.roll())
    }

    /// Vertical-speed validation also covers the implicit level profile.
    pub fn validate_path(&self) -> Result<(), InitialisationError> {
        A32nxFlightPath::validate(self.profile.vertical_speed())
    }

    /// Seed both ramps from fresh observations. A pre-loading sample sets
    /// the deadline but cannot be used to command the aircraft after loading.
    pub fn prepare(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
        equipment: &mut Equipment,
    ) -> Result<Frame, InitialisationError> {
        self.altitude = None;
        self.speed = None;
        self.observe_conditions(sim, now, &Phase::Repositioning, equipment, true)
    }

    /// Re-inhibition needs only the airborne check and the last bank sample.
    /// The new ramp starts on the following update.
    pub fn observe(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
        phase: &mut Phase,
        equipment: &mut Equipment,
    ) -> Result<Frame, InitialisationError> {
        if let Phase::Planned { bank, .. } = phase {
            Self::require_airborne(sim)?;
            return Ok(Frame {
                now,
                pitch: None,
                bank: bank.take(),
                speed: airspeed::Command::default(),
            });
        }
        self.observe_conditions(sim, now, phase, equipment, false)
    }

    /// Reject ground contact before any pitch-feedback or re-inhibition writes.
    fn require_airborne(sim: &mut dyn Simulator) -> Result<(), InitialisationError> {
        if landing_gear::read_on_ground(sim)? {
            return Err(InitialisationError::GroundContactDuringPitchSetup);
        }
        Ok(())
    }

    /// Read flight conditions before any writes. Gear shares both the airborne
    /// check for pitch feedback and the IAS/Mach readings for speed setup.
    fn observe_conditions(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
        phase: &Phase,
        equipment: &mut Equipment,
        first: bool,
    ) -> Result<Frame, InitialisationError> {
        let pitch_feedback = phase.released() && self.profile.pitch().is_some();
        if pitch_feedback {
            Self::require_airborne(sim)?;
        }
        let gear_speed = equipment.observe(sim, pitch_feedback)?;
        let pitch = self
            .profile
            .pitch_seed()
            .map(|target| Orientation::pitch(sim, target))
            .transpose()?;
        let bank = self
            .profile
            .roll()
            .map(|target| Orientation::bank(sim, target))
            .transpose()?;
        self.advance_altitude(sim, now, phase)?;
        let mut frame = Frame {
            now,
            pitch,
            bank,
            speed: airspeed::Command::default(),
        };
        // Thrust compensation uses this frame's pre-command vertical guidance.
        self.advance_path(sim, phase, first, &frame)?;
        frame.speed = self.advance_speed(sim, now, phase, gear_speed, equipment.gear_pending())?;
        Ok(frame)
    }

    /// Use the lead-in height until the measured approach replaces it.
    fn advance_altitude(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
        phase: &Phase,
    ) -> Result<(), InitialisationError> {
        let Some((reference, target)) = self.altitude_target else {
            return Ok(());
        };
        let seed = self.profile.altitude_seed(phase, target)?;
        self.altitude = Some(A32nxAltitude::prepare(
            sim,
            reference,
            seed,
            now,
            self.altitude.as_ref(),
        )?);
        Ok(())
    }

    /// A final pitch ramp suspends both speed sampling and throttle commands.
    fn advance_speed(
        &mut self,
        sim: &mut dyn Simulator,
        now: Duration,
        phase: &Phase,
        gear_speed: Option<Speeds>,
        gear_pending: bool,
    ) -> Result<airspeed::Command, InitialisationError> {
        let Some(target) = self
            .speed_target
            .filter(|_| !matches!(phase, Phase::FinalRamp(_)))
        else {
            return Ok(airspeed::Command::default());
        };
        let (indicated, mach) = match gear_speed {
            Some(speed) => (speed.indicated, Some(speed.mach)),
            None => (air_data::read_indicated(sim)?, None),
        };
        if let Some(speed) = &mut self.speed {
            let excess_climb = self.path.as_ref().and_then(A32nxFlightPath::excess_climb);
            return speed.advance(sim, indicated, mach, now, gear_pending, excess_climb);
        }
        let (speed, command) =
            A32nxAirspeed::prepare(sim, indicated, mach, target, now, gear_pending)?;
        self.speed = Some(speed);
        Ok(command)
    }

    /// Check the vertical-speed interface before loading or starting a ramp,
    /// and throughout speed setup. Pitch profiles never need this observation.
    fn advance_path(
        &mut self,
        sim: &mut dyn Simulator,
        phase: &Phase,
        first: bool,
        frame: &Frame,
    ) -> Result<(), InitialisationError> {
        let (Some(pitch), Some(bank)) = (&frame.pitch, &frame.bank) else {
            return Ok(());
        };
        let feedback = match self.profile.vertical_speed() {
            Some(target) if first || phase.released() || self.speed_target.is_some() => {
                Feedback::VerticalSpeed {
                    target,
                    observed: flight_path::read_vertical_speed(sim)?,
                }
            }
            Some(_) => return Ok(()),
            None => Feedback::Pitch,
        };
        if !phase.released() {
            return Ok(());
        }
        let altitude =
            self.altitude_target
                .zip(self.altitude.as_ref())
                .map(|((_, target), current)| flight_path::AltitudeSample {
                    target,
                    observed: current.observed,
                    direction: self.profile.direction(phase),
                });
        let sample = FlightSample {
            trim: ths::read_trim_degrees(sim)?,
            pitch,
            bank,
            feedback,
            altitude,
        };
        self.path = Some(A32nxFlightPath::advance(
            sample,
            frame.now,
            self.path.as_ref(),
        ));
        Ok(())
    }

    /// Keep the aircraft write order explicit. The first unforced update is
    /// the update after release, never the one that submits the last seed.
    pub fn submit(
        &mut self,
        sim: &mut dyn Simulator,
        phase: &mut Phase,
        frame: &Frame,
        equipment: &Equipment,
        overrides: &mut Overrides,
    ) -> Result<(), InitialisationError> {
        if let Phase::Planned { approach, .. } = phase {
            overrides.inhibit(sim)?;
            overrides.command_sticks(sim, [0.0; 2])?;
            // Retain thrust history across the second positioning ramp.
            self.path = None;
            self.altitude = None;
            *phase = Phase::FinalRamp(*approach);
            return Ok(());
        }

        equipment.submit_surfaces(sim, matches!(phase, Phase::Repositioning))?;
        if !phase.released() || !self.controlled() {
            if let Some(pitch) = &frame.pitch {
                pitch.submit(sim)?;
            }
            if let Some(bank) = &frame.bank {
                bank.submit(sim)?;
            }
            if let Some(altitude) = &self.altitude {
                altitude.submit(sim)?;
            }
        }
        equipment.submit_gear(sim)?;
        frame.speed.submit(sim)?;
        if let Some(path) = &self.path {
            overrides.command_sticks(sim, path.stick_axes())?;
        }
        if self.ready_for_release(phase, frame) {
            overrides.resume(sim).map_err(InitialisationError::Submit)?;
            *phase = self.after_release(phase, frame.now);
            println!("TESTPILOT: {AIRCRAFT_READY}=1; stabilising with unforced flight controls");
        }
        Ok(())
    }

    /// Explicit pitch must settle at the seed. A level pitch seed for vertical
    /// speed is released once both ramps meet their release conditions.
    fn ready_for_release(&self, phase: &Phase, frame: &Frame) -> bool {
        !phase.released()
            && (self.profile.pitch().is_none()
                || frame.pitch.as_ref().is_some_and(Orientation::is_ready))
            && self
                .altitude
                .as_ref()
                .is_none_or(A32nxAltitude::ready_for_release)
            && self
                .speed
                .as_ref()
                .is_none_or(A32nxAirspeed::ready_for_release)
    }

    /// Begin verification only once the simulator has accepted the release.
    fn after_release(&mut self, phase: &Phase, now: Duration) -> Phase {
        if let Some(speed) = &mut self.speed {
            speed.begin_stabilising(now);
        }
        match phase {
            Phase::FinalRamp(plan) => Phase::Capturing(*plan, now),
            _ if self.profile.pitch().is_some() && self.altitude_target.is_some() => {
                Phase::Measuring(PitchProbe::new(now))
            }
            _ => Phase::Stabilising(now),
        }
    }

    /// Check the current frame against the playback target, never the staging seed.
    fn altitude_ready(&self, phase: &Phase, frame: &Frame, target: f64) -> bool {
        if !matches!(phase, Phase::Stabilising(_) | Phase::Capturing(..)) {
            return false;
        }
        if let Some(path) = &self.path {
            return path.altitude_ready(target);
        }
        self.altitude.as_ref().is_some_and(|a| a.is_ready(target))
            && frame.pitch.as_ref().is_none_or(Orientation::is_ready)
            && frame.roll_ready(false)
    }

    /// Gate speed verification on equipment and loading, independently of the
    /// flight-path dwell. The probe requires all three groups to have settled.
    pub fn check_readiness(
        &mut self,
        phase: &mut Phase,
        frame: Frame,
        configuration_ready: bool,
    ) -> Result<(), InitialisationError> {
        let speed_ready = self.speed.as_ref().is_none_or(A32nxAirspeed::is_ready);
        let path_ready =
            !self.controlled() || self.path.as_ref().is_some_and(A32nxFlightPath::is_ready);
        if (!configuration_ready || !phase.released())
            && let Some(speed) = &mut self.speed
        {
            speed.invalidate_stability();
        }
        self.pending = Pending {
            altitude: self
                .altitude_target
                .filter(|(_, target)| !self.altitude_ready(phase, &frame, *target))
                .map(|(r, _)| r),
            speed: self.speed_target.is_some() && (!configuration_ready || !speed_ready),
            path: self.profile.longitudinal().filter(|_| !path_ready),
            roll: self.explicit_roll && !frame.roll_ready(self.path.is_some()),
        };

        if configuration_ready
            && self.is_ready()
            && self.controlled()
            && let Phase::Stabilising(released) | Phase::Capturing(_, released) = phase
        {
            println!(
                "TESTPILOT: stabilisation complete t={:.6} s elapsed={:.3} s",
                frame.now.as_secs_f64(),
                (frame.now - *released).as_secs_f64()
            );
        }

        let (Some(path), Some((reference, target)), Some(mode)) = (
            &self.path,
            self.altitude_target,
            self.profile.longitudinal(),
        ) else {
            return Ok(());
        };
        path.check_missed_altitude(
            reference.field(),
            target,
            self.profile.direction(phase),
            mode,
        )?;
        if let Phase::Measuring(probe) = phase
            && let Some(approach) = probe.observe(
                path,
                target,
                configuration_ready && path_ready && speed_ready,
            )?
        {
            *phase = Phase::Planned {
                approach,
                bank: frame.bank,
            };
        }
        Ok(())
    }

    /// All effective flight conditions must be ready on the same update.
    pub fn is_ready(&self) -> bool {
        self.pending.altitude.is_none()
            && !self.pending.speed
            && self.pending.path.is_none()
            && !self.pending.roll
    }

    /// Format only the outstanding targets, in configuration order.
    pub fn append_pending(&self, fields: &mut Vec<&'static str>) {
        if let Some(reference) = self.pending.altitude {
            fields.push(reference.field());
        }
        if self.pending.speed {
            fields.push("calibrated_airspeed");
        }
        if let Some(mode) = self.pending.path {
            fields.push(match mode {
                Longitudinal::Pitch(_) => "pitch",
                Longitudinal::VerticalSpeed(_) => "vertical_speed",
            });
        }
        if self.pending.roll {
            fields.push("roll");
        }
    }

    /// Include the longer initial ramp plus any approach allowance.
    pub fn timeout_seconds(&self, allowance: f64, gear_pending: bool) -> f64 {
        let altitude = self
            .altitude
            .as_ref()
            .map_or(0.0, A32nxAltitude::ramp_seconds);
        let speed = self
            .speed
            .as_ref()
            .map_or(0.0, |speed| speed.ramp_seconds(gear_pending));
        let lead = self
            .altitude_target
            .map_or(0.0, |_| self.profile.approach_seconds());
        allowance + altitude.max(speed) + lead
    }

    /// Fresh deviations and cached verification state at the deadline.
    pub fn describe(&self, sim: &mut dyn Simulator, natural_flight: bool, output: &mut String) {
        if let Some((reference, target)) = self.altitude_target {
            reference.describe(sim, target, output);
        }
        if let Some(target) = self.speed_target {
            airspeed::describe(sim, target, self.speed.as_ref(), output);
        }
        let pitch = if natural_flight {
            self.profile.pitch()
        } else {
            self.profile.pitch_seed()
        };
        orientation::describe(sim, pitch, self.profile.roll(), natural_flight, output);
        flight_path::describe(
            sim,
            self.profile.vertical_speed(),
            self.path.as_ref(),
            output,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use testpilot_config::Altitude;

    #[test]
    fn only_altitude_or_speed_adds_implicit_flight_targets() {
        let equipment = InitialisationConfig {
            flaps: Some(2),
            ..Default::default()
        };
        assert!(matches!(Profile::resolve(&equipment), Profile::None));
        let roll = InitialisationConfig {
            roll: Some(12.0),
            ..equipment
        };
        let profile = Profile::resolve(&roll);
        assert_eq!(profile.roll(), Some(12.0));
        assert!(profile.longitudinal().is_none());
        assert!(profile.pitch_seed().is_none());

        for targets in [
            InitialisationConfig {
                altitude: Some(Altitude::Pressure(9500.0)),
                ..equipment
            },
            InitialisationConfig {
                calibrated_airspeed: Some(200.0),
                ..roll
            },
        ] {
            let profile = Profile::resolve(&targets);
            assert_eq!(profile.roll(), targets.roll.or(Some(0.0)));
            assert_eq!(profile.vertical_speed(), Some(0.0));
            assert_eq!(profile.pitch_seed(), Some(0.0));
            assert!(profile.pitch().is_none());
        }
    }

    #[test]
    fn pitch_uses_a_measured_approach_and_vertical_speed_uses_a_fixed_lead() {
        let targets = InitialisationConfig {
            altitude: Some(Altitude::Pressure(10000.0)),
            longitudinal: Some(Longitudinal::Pitch(2.5)),
            ..Default::default()
        };
        let pitch = Profile::resolve(&targets);
        assert_eq!(pitch.pitch_seed(), Some(2.5));
        assert!(pitch.vertical_speed().is_none());
        assert_eq!(
            pitch.altitude_seed(&Phase::Repositioning, 10000.0).unwrap(),
            11800.0
        );
        let approach = PitchApproach {
            seed: 10123.0,
            direction: -1.0,
        };
        assert_eq!(
            pitch
                .altitude_seed(&Phase::FinalRamp(approach), 10000.0)
                .unwrap(),
            approach.seed
        );
        assert_eq!(pitch.direction(&Phase::Repositioning), 0.0);
        assert_eq!(
            pitch.direction(&Phase::Capturing(approach, Duration::ZERO)),
            -1.0
        );
        assert_eq!(pitch.approach_seconds(), 120.0);

        for speed in [-500.0, 0.0, 500.0] {
            let profile = Profile::resolve(&InitialisationConfig {
                longitudinal: Some(Longitudinal::VerticalSpeed(speed)),
                ..targets
            });
            assert_eq!(
                profile
                    .altitude_seed(&Phase::Repositioning, 10000.0)
                    .unwrap(),
                10000.0 - speed
            );
            assert_eq!(
                profile.direction(&Phase::Stabilising(Duration::ZERO)),
                speed / 500.0
            );
            assert_eq!(
                profile.approach_seconds(),
                if speed == 0.0 { 0.0 } else { 60.0 }
            );
        }
    }
}
