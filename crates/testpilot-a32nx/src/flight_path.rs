//! Automatic sidestick feedback after releasing repositioning and manual trim.
//! Airborne Normal Law operation is an operator precondition.
//!
//! Interfaces verified against A32NX ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d:
//! SimConnectInterface.cpp normalises both axis events by 16384; FlyByWireInterface.cpp
//! negates them for the ELAC sidestick inputs.

use std::time::Duration;

use crate::InitialisationError;
use testpilot_config::Longitudinal;
use testpilot_core::Simulator;

use crate::altitude::ALTITUDE_TOLERANCE;
use crate::orientation::{ANGLE_TOLERANCE, Orientation};

/// Vertical-speed readback shared by setup feedback and timeout diagnostics.
pub const VERTICAL_SPEED: &str = "A:VERTICAL SPEED";
/// Same sidestick events consumed by the A32NX ELAC input path.
pub const STICK_EVENTS: [&str; 2] = ["K:AXIS_ELEVATOR_SET", "K:AXIS_AILERONS_SET"];
/// Inclusive vertical-speed tolerance in ft/min.
const VS_TOLERANCE: f64 = 50.0;
/// Time reserved before the requested altitude for establishing a steady climb/descent.
pub const ALTITUDE_LEAD_SECONDS: f64 = 60.0;
/// Vertical clearance above the playback target for measuring the natural flight path.
pub const PITCH_PROBE_CLEARANCE: f64 = 1800.0;
/// Extra time for the pitch probe and the flight from the calculated approach altitude.
pub const PITCH_APPROACH_ALLOWANCE: f64 = 120.0;
/// Required interval with neutral stick and settled trim.
const STABLE_TIME: Duration = Duration::from_secs(3);
/// Maximum automatic sidestick deflection; the output is a physical actuator demand.
const MAX_STICK: f64 = 0.2;
/// Limit changes to automatic sidestick deflection per simulator second.
const STICK_RATE: f64 = 0.2;
/// Centre the flight path before reaching the wider altitude acceptance boundary.
const ALTITUDE_CONTROL_BAND: f64 = 5.0;

/// Vertical component of the aircraft velocity in feet per minute, positive climb.
pub fn read_vertical_speed(simulator: &mut dyn Simulator) -> Result<f64, InitialisationError> {
    crate::configuration::read_simvar(simulator, VERTICAL_SPEED, "feet/minute")
}

/// Report the commanded vertical speed and the last completed trim observation.
pub fn describe(
    simulator: &mut dyn Simulator,
    vertical_speed: Option<f64>,
    path: Option<&A32nxFlightPath>,
    output: &mut String,
) {
    if let Some(target) = vertical_speed {
        crate::configuration::describe_deviation(
            output,
            "vertical_speed",
            target,
            read_vertical_speed(simulator),
            VS_TOLERANCE,
            "ft/min",
        );
    }
    if let Some(path) = path {
        output.push_str(&format!(
            "\n  flight_path: settled={} trim_rate={:?} deg/s",
            path.is_ready(),
            path.trim_rate
        ));
    }
}

/// A measured pitch approach using the same altitude reference as playback.
#[derive(Debug, Clone, Copy)]
pub struct PitchApproach {
    /// Repositioning altitude calculated from the settled altitude trend.
    pub seed: f64,
    /// Expected direction of travel through the playback altitude.
    pub direction: f64,
}

/// Records the altitude trend while the natural-flight readiness conditions hold.
#[derive(Debug)]
pub struct PitchProbe {
    /// First release from repositioning, used to estimate time to settle again.
    released_at: Duration,
    /// First settled altitude and its timestamp.
    baseline: Option<(Duration, f64)>,
}

impl PitchProbe {
    /// Starts one measurement after releasing the aircraft systems.
    pub const fn new(released_at: Duration) -> Self {
        Self {
            released_at,
            baseline: None,
        }
    }

    /// Calculates the lead-in once the altitude trend has been sampled under steady conditions.
    pub fn observe(
        &mut self,
        path: &A32nxFlightPath,
        target: f64,
        ready: bool,
    ) -> Result<Option<PitchApproach>, InitialisationError> {
        let Some(altitude) = path.altitude.filter(|_| ready) else {
            self.baseline = None;
            return Ok(None);
        };
        let (started_at, starting_altitude) = *self.baseline.get_or_insert((path.time, altitude));
        let elapsed = path.time - started_at;
        if elapsed < STABLE_TIME {
            return Ok(None);
        }
        let rate = (altitude - starting_altitude) / elapsed.as_secs_f64();
        let settling_allowance = (started_at - self.released_at).as_secs_f64() + 5.0;
        let travel = rate * settling_allowance;
        let (seed, direction) = if travel.abs() <= ALTITUDE_CONTROL_BAND {
            (target, 0.0)
        } else {
            (target - travel, rate.signum())
        };
        if !seed.is_finite() || seed <= 0.0 {
            return Err(InitialisationError::InvalidPitchApproachAltitude { target, rate, seed });
        }
        println!(
            "TESTPILOT: pitch approach rate={rate:+.2} ft/s seed={seed:.2} ft target={target:.2} ft"
        );
        Ok(Some(PitchApproach { seed, direction }))
    }
}

/// The vertical-speed interface is never sampled for pitch feedback.
pub enum Feedback {
    /// Use the observed pitch angle and angular rate.
    Pitch,
    /// Vertical speeds in ft/min, positive for climb.
    VerticalSpeed {
        /// Requested rate.
        target: f64,
        /// Simulator readback before any command.
        observed: f64,
    },
}

/// Playback altitude and readback refer to the same datum, in feet.
pub struct AltitudeSample {
    /// Desired playback altitude, independent of the repositioning seed.
    pub target: f64,
    /// Pressure altitude or height above ground.
    pub observed: f64,
    /// Climb +1, descent -1, or 0 during level flight and pitch measurement.
    pub direction: f64,
}

impl AltitudeSample {
    /// A crossing is eligible on a single frame in the expected direction.
    fn crossed(&self, previous: Option<f64>) -> bool {
        previous.is_some_and(|old| {
            (old - self.target) * self.direction < 0.0
                && (self.observed - self.target) * self.direction >= 0.0
        })
    }
}

/// Inputs used together for one natural-flight update.
pub struct FlightSample<'a> {
    /// Stabilizer angle in degrees.
    pub trim: f64,
    /// Pitch angle and rate before submission.
    pub pitch: &'a Orientation,
    /// Unwrapped bank angle and roll rate.
    pub bank: &'a Orientation,
    /// Active longitudinal control law.
    pub feedback: Feedback,
    /// Present only for a configured altitude.
    pub altitude: Option<AltitudeSample>,
}

/// Longitudinal feedback before rate damping and stick limits.
struct Guidance {
    /// Normalised pitch correction.
    correction: f64,
    /// Inside the longitudinal acceptance limits.
    ready: bool,
    /// Keep correcting altitude within the outer acceptance band.
    needs_capture: bool,
    /// Observed and commanded vertical speeds for diagnostics.
    speeds: Option<(f64, f64)>,
}

impl FlightSample<'_> {
    /// Follow a fixed altitude at zero vertical speed or a time-based line
    /// from the first natural observation during climb and descent.
    fn guidance(&self, reference: Option<(f64, Duration)>, now: Duration) -> Guidance {
        match self.feedback {
            Feedback::Pitch => Guidance {
                correction: 0.025 * (self.pitch.target - self.pitch.observed),
                ready: self.pitch.is_ready(),
                needs_capture: false,
                speeds: None,
            },
            Feedback::VerticalSpeed { target, observed } => {
                let path_error = self.altitude.as_ref().map_or(0.0, |altitude| {
                    let goal = if target == 0.0 {
                        altitude.target
                    } else {
                        let (height, start) = reference.unwrap_or((altitude.observed, now));
                        height + target * (now - start).as_secs_f64() / 60.0
                    };
                    goal - altitude.observed
                });
                let demanded = target + (path_error * 6.0).clamp(-500.0, 500.0);
                Guidance {
                    correction: (demanded - observed) * 0.00008,
                    ready: (observed - target).abs() <= VS_TOLERANCE
                        && path_error.abs() <= ALTITUDE_TOLERANCE,
                    needs_capture: path_error.abs() > ALTITUDE_CONTROL_BAND,
                    speeds: Some((observed, demanded)),
                }
            }
        }
    }
}

/// Limit deflection changes using elapsed simulator seconds.
fn slew(previous: [f64; 2], desired: [f64; 2], elapsed: Duration) -> [f64; 2] {
    let limit = STICK_RATE * elapsed.as_secs_f64();
    std::array::from_fn(|i| previous[i] + (desired[i] - previous[i]).clamp(-limit, limit))
}

/// Flight-path observations and controller history for one stabilisation phase.
#[derive(Debug)]
pub struct A32nxFlightPath {
    /// Latest stabilizer position in degrees.
    trim: f64,
    /// Measured trim movement in degrees per second; absent on the first sample.
    trim_rate: Option<f64>,
    /// Latest normalised nose-up/right-bank sidestick requests.
    sticks: [f64; 2],
    /// Observation timestamp.
    time: Duration,
    /// Start of the unforced verification interval.
    stable_since: Option<Duration>,
    /// Initial natural-flight altitude in feet and its simulator timestamp.
    reference: Option<(f64, Duration)>,
    /// Latest altitude in feet in the configured reference.
    altitude: Option<f64>,
    /// Target altitude was crossed on this update in the demanded direction.
    crossed_altitude: bool,
}

impl A32nxFlightPath {
    /// Reject non-finite vertical speed targets before issuing commands.
    pub fn validate(vertical_speed: Option<f64>) -> Result<(), InitialisationError> {
        if vertical_speed.is_some_and(|target| !target.is_finite()) {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "vertical speed must be finite",
            });
        }
        Ok(())
    }

    /// Chooses the reposition height on the approach side of the playback altitude.
    pub fn reposition_altitude(
        target: f64,
        vertical_speed: f64,
    ) -> Result<f64, InitialisationError> {
        let start = target - vertical_speed * ALTITUDE_LEAD_SECONDS / 60.0;
        if !start.is_finite() || start <= 0.0 {
            return Err(InitialisationError::InvalidFlightPath {
                reason: "climb/descent lead-in must have a finite positive altitude",
            });
        }
        Ok(start)
    }

    /// Estimate trim movement without advancing the clock on repeated callbacks.
    fn trim_rate(&self, trim: f64, elapsed: Duration) -> Option<f64> {
        if elapsed.is_zero() {
            if trim == self.trim {
                self.trim_rate
            } else {
                None
            }
        } else {
            Some((trim - self.trim) / elapsed.as_secs_f64())
        }
    }

    /// Advance one observation using only the previous controller state.
    pub fn advance(sample: FlightSample<'_>, now: Duration, previous: Option<&Self>) -> Self {
        let elapsed = previous.map_or(Duration::ZERO, |p| now - p.time);
        let altitude = sample.altitude.as_ref().map(|a| a.observed);
        let reference = match sample.feedback {
            Feedback::Pitch => None,
            Feedback::VerticalSpeed { .. } => previous
                .and_then(|p| p.reference)
                .or_else(|| altitude.map(|height| (height, now))),
        };
        let guidance = sample.guidance(reference, now);
        let bank_error =
            (sample.bank.target - sample.bank.observed + 180.0).rem_euclid(360.0) - 180.0;
        let near_path = guidance.ready && bank_error.abs() <= ANGLE_TOLERANCE;
        let desired = if !near_path || guidance.needs_capture {
            [
                (guidance.correction - sample.pitch.rate * 0.04).clamp(-MAX_STICK, MAX_STICK),
                (bank_error * 0.025 - sample.bank.rate * 0.04).clamp(-MAX_STICK, MAX_STICK),
            ]
        } else {
            [0.0; 2]
        };
        let sticks = slew(previous.map_or([0.0; 2], |p| p.sticks), desired, elapsed);
        let trim_rate = previous.and_then(|p| p.trim_rate(sample.trim, elapsed));
        let steady = near_path
            && sticks.iter().all(|v| v.abs() <= 0.005)
            && trim_rate.is_some_and(|rate| rate.abs() <= 0.02);
        let stable_since = steady.then(|| previous.and_then(|p| p.stable_since).unwrap_or(now));
        let crossed_altitude = sample
            .altitude
            .as_ref()
            .is_some_and(|a| a.crossed(previous.and_then(|p| p.altitude)));
        let next = Self {
            trim: sample.trim,
            trim_rate,
            sticks,
            time: now,
            stable_since,
            reference,
            altitude,
            crossed_altitude,
        };
        if previous.is_none_or(|previous| now.as_secs() != previous.time.as_secs()) {
            next.log_step(&sample, &guidance);
        }
        next
    }

    /// Report the active control law and the resulting normalised stick demand.
    fn log_step(&self, sample: &FlightSample<'_>, guidance: &Guidance) {
        let Self {
            time: now,
            altitude,
            sticks,
            trim,
            trim_rate,
            ..
        } = *self;
        let pitch = sample.pitch;
        let pitch_rate = sample.pitch.rate;
        let bank = sample.bank.observed;
        if let Some((observed, demanded)) = guidance.speeds {
            println!(
                "TESTPILOT: flight path t={:.6} s altitude={altitude:?} ft vertical_speed={observed:+.1} ft/min demanded_vs={demanded:+.1} ft/min pitch={:.3} deg pitch_rate={pitch_rate:+.3} deg/s bank={bank:.3} deg sticks=({:+.4},{:+.4}) trim={trim:+.3} deg trim_rate={trim_rate:?} deg/s",
                now.as_secs_f64(),
                pitch.observed,
                sticks[0],
                sticks[1],
            );
        } else {
            println!(
                "TESTPILOT: flight path t={:.6} s altitude={altitude:?} ft pitch_target={:.3} deg pitch={:.3} deg pitch_rate={pitch_rate:+.3} deg/s bank={bank:.3} deg sticks=({:+.4},{:+.4}) trim={trim:+.3} deg trim_rate={trim_rate:?} deg/s",
                now.as_secs_f64(),
                pitch.target,
                pitch.observed,
                sticks[0],
                sticks[1],
            );
        }
    }

    /// Convert normalised deflections to the verified A32NX axis event range.
    pub fn stick_axes(&self) -> [f64; 2] {
        self.sticks.map(|stick| (-stick * 16384.0).round())
    }

    /// All flight-path checks have held with nearly neutral stick and settled trim for three seconds.
    pub fn is_ready(&self) -> bool {
        self.stable_since
            .is_some_and(|since| self.time - since >= STABLE_TIME)
    }

    /// Level flight captures a fixed altitude; a climb/descent gates playback on arrival/crossing.
    pub fn altitude_ready(&self, target: f64) -> bool {
        self.altitude.is_some_and(|current| {
            (current - target).abs() <= ALTITUDE_TOLERANCE || self.crossed_altitude
        })
    }

    /// A crossing is eligible for capture on the crossing update only.
    pub fn check_missed_altitude(
        &self,
        field: &'static str,
        target: f64,
        direction: f64,
        mode: Longitudinal,
    ) -> Result<(), InitialisationError> {
        if let Some(current) = self.altitude
            && !self.crossed_altitude
            && (current - target) * direction > ALTITUDE_TOLERANCE
        {
            return Err(match mode {
                Longitudinal::Pitch(pitch) => InitialisationError::MissedPitchPlaybackAltitude {
                    field,
                    target,
                    current,
                    pitch,
                },
                Longitudinal::VerticalSpeed(vertical_speed) => {
                    InitialisationError::MissedPlaybackAltitude {
                        field,
                        target,
                        current,
                        vertical_speed,
                    }
                }
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Setup, testing::*};
    use testpilot_config::InitialisationConfig;
    use testpilot_core::{Aircraft, Progress};

    #[test]
    fn sidestick_signs_and_slew_use_irregular_simulator_time() {
        for target in [-1000.0, 1000.0] {
            let mut simulator = flight_simulator();
            let pitch = Orientation::pitch(&mut simulator, 0.0).unwrap();
            let bank = Orientation::bank(&mut simulator, 10.0).unwrap();
            let mut previous = None;
            let mut last = [0.0; 2];
            let mut previous_time = 100.0;
            for now in [100.0, 100.0, 100.1, 100.35, 100.8, 101.3] {
                let sample = FlightSample {
                    pitch: &pitch,
                    bank: &bank,
                    trim: 0.0,
                    feedback: Feedback::VerticalSpeed {
                        target,
                        observed: 0.0,
                    },
                    altitude: None,
                };
                let path = A32nxFlightPath::advance(sample, duration(now), previous.as_ref());
                for (i, axis) in path.stick_axes().into_iter().enumerate() {
                    assert!(axis.abs() <= 3277.0);
                    assert!((axis - last[i]).abs() <= 0.2 * 16384.0 * (now - previous_time) + 1.0);
                    last[i] = axis;
                }
                previous = Some(path);
                previous_time = now;
            }
            assert_eq!(last[0].signum(), -target.signum());
            assert!(last[1] < 0.0);
        }
    }

    #[test]
    fn crossing_counts_only_arrival_in_the_expected_direction() {
        for direction in [-1.0, 1.0] {
            let mut sample = AltitudeSample {
                target: 10000.0,
                observed: 10000.0,
                direction,
            };
            assert!(!sample.crossed(None));
            assert!(sample.crossed(Some(10000.0 - direction)));
            assert!(!sample.crossed(Some(10000.0 + direction)));
            sample.observed += direction;
            assert!(!sample.crossed(Some(10000.0)));
            assert!(sample.crossed(Some(10000.0 - direction)));
            sample.direction = 0.0;
            assert!(!sample.crossed(Some(10000.0 - direction)));
        }
    }

    #[test]
    fn trim_settling_requires_elapsed_time_and_duplicate_samples_preserve_or_reset_the_window() {
        let mut simulator = flight_simulator();
        let targets = InitialisationConfig {
            longitudinal: Some(Longitudinal::VerticalSpeed(0.0)),
            ..InitialisationConfig::default()
        };
        let mut aircraft = Setup::new(targets, duration(100.0));
        for now in [100.0, 100.0, 100.5, 100.5, 101.5] {
            assert_eq!(
                aircraft.update(&mut simulator, duration(now)).unwrap(),
                Progress::Waiting
            );
        }
        simulator.set_reads(crate::ths::TRIM_POSITION, [44.0; 16]);
        for now in [101.5, 101.5, 102.0, 104.999, 104.999] {
            assert_eq!(
                aircraft.update(&mut simulator, duration(now)).unwrap(),
                Progress::Waiting
            );
        }
        assert_eq!(
            aircraft.update(&mut simulator, duration(105.0)).unwrap(),
            Progress::Ready
        );
    }
}
