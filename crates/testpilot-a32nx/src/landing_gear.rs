//! A32NX landing gear target preparation, command submission and lock readback.
//!
//! Mappings verified against FlyByWire aircraft revision
//! ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d: systems_wasm gear aspect,
//! common landing_gear and shared/arinc429 implementations.

use crate::InitialisationError;
use testpilot_config::LandingGear;
use testpilot_core::Simulator;

use crate::configuration::{read_native, read_simvar};

/// Simulator contact state; gear-up commands wait for an airborne observation.
pub const SIM_ON_GROUND: &str = "A:SIM ON GROUND";

/// Reads and validates the simulator's ground-contact state.
pub fn read_on_ground(simulator: &mut dyn Simulator) -> Result<bool, InitialisationError> {
    match read_simvar(simulator, SIM_ON_GROUND, "bool")? {
        0.0 => Ok(false),
        1.0 => Ok(true),
        value => Err(InitialisationError::InvalidReadback {
            variable: SIM_ON_GROUND,
            value,
            reason: "ground state must be exactly 0 or 1",
        }),
    }
}

/// SDK Mach readback for the published A32NX gear operating limits.
pub const AIRSPEED_MACH: &str = "A:AIRSPEED MACH";

/// Packed discrete word 1 from each computer, including gear and door locks.
pub const GEAR_VARIABLES: [&str; 2] = [
    "L:A32NX_LGCIU_1_DISCRETE_WORD_1",
    "L:A32NX_LGCIU_2_DISCRETE_WORD_1",
];

/// Discrete bit 29: gear selected down.
const GEAR_SELECTED_DOWN: u32 = 1 << 28;
/// Discrete bits 17-19: gear doors not closed and locked.
const DOORS_NOT_CLOSED: u32 = 0b111 << 16;
/// Discrete bits 11-13: gears not uplocked while up is selected.
const GEARS_NOT_UPLOCKED: u32 = 0b111 << 10;
/// Discrete bits 23-25: individual gears downlocked.
const GEARS_DOWNLOCKED: u32 = 0b111 << 22;

/// Ground contact blocks retraction readiness. Excess speed only withholds
/// the command, so an already locked gear can still be confirmed.
#[derive(Debug)]
enum Permission {
    /// Waiting for IAS and Mach within the operating envelope.
    AwaitingSpeed,
    /// Cannot accept gear-up on the ground.
    Grounded,
    /// The absolute event may be sent.
    Allowed,
}

/// One configured gear selection and its latest operating constraints.
#[derive(Debug)]
pub struct A32nxLandingGear {
    /// Requested position used for both the event and lock verification.
    target: LandingGear,
    /// Permission determined before any commands on the current frame.
    permission: Permission,
}

impl A32nxLandingGear {
    /// Check both interfaces and the gear-extended speed limit once.
    pub fn prepare(
        simulator: &mut dyn Simulator,
        target: LandingGear,
        speed: Option<f64>,
    ) -> Result<Self, InitialisationError> {
        const MAX_EXTENDED_KNOTS: f64 = 280.0;
        for variable in GEAR_VARIABLES {
            read_native(simulator, variable)?;
        }
        if target == LandingGear::Down
            && let Some(target) = speed
            && target > MAX_EXTENDED_KNOTS
        {
            return Err(InitialisationError::GearExtendedSpeedLimit {
                target,
                maximum: MAX_EXTENDED_KNOTS,
            });
        }
        Ok(Self {
            target,
            permission: Permission::AwaitingSpeed,
        })
    }

    /// Share the measured IAS with the speed controller. Pitch stabilisation may
    /// already have checked that the aircraft is airborne this update.
    pub fn observe(
        &mut self,
        simulator: &mut dyn Simulator,
        airborne_checked: bool,
    ) -> Result<f64, InitialisationError> {
        let on_ground =
            self.target == LandingGear::Up && !airborne_checked && read_on_ground(simulator)?;
        let observed = crate::airspeed::read_calibrated(simulator)?;
        let mach = read_simvar(simulator, AIRSPEED_MACH, "mach")?;
        self.permission = self.permission_for(on_ground, observed, mach)?;
        Ok(observed)
    }

    /// Select the absolute gear event using observed knots and Mach.
    fn permission_for(
        &self,
        on_ground: bool,
        airspeed: f64,
        mach: f64,
    ) -> Result<Permission, InitialisationError> {
        if mach < 0.0 {
            return Err(InitialisationError::InvalidReadback {
                variable: AIRSPEED_MACH,
                value: mach,
                reason: "gear operating speed must be non-negative",
            });
        }
        // Published A32NX VLO: retraction 220 kt/M0.54, extension 250 kt/M0.60.
        let (maximum_airspeed, maximum_mach) = match self.target {
            LandingGear::Up => (220.0, 0.54),
            LandingGear::Down => (250.0, 0.60),
        };
        Ok(if on_ground {
            Permission::Grounded
        } else if (0.0..=maximum_airspeed).contains(&airspeed) && mach <= maximum_mach {
            Permission::Allowed
        } else {
            Permission::AwaitingSpeed
        })
    }

    /// Submits the prepared absolute landing gear event.
    pub fn submit(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
        if matches!(self.permission, Permission::Allowed) {
            simulator
                .write(gear_event(self.target), 0.0, None)
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }

    /// Read both computers, even when one confirms the full set of locks.
    /// Never combine partial locks reported by separate computers.
    pub fn is_ready(&self, simulator: &mut dyn Simulator) -> Result<bool, InitialisationError> {
        let mut ready = false;
        for variable in GEAR_VARIABLES {
            let word = decode_discrete_word(variable, read_native(simulator, variable)?)?;
            ready |= word.is_some_and(|word| locks_ready(word, self.target));
        }
        Ok(!matches!(self.permission, Permission::Grounded) && ready)
    }
}

/// Decodes an A32NX discrete ARINC word, accepting only Normal Operation status.
fn decode_discrete_word(
    variable: &'static str,
    value: f64,
) -> Result<Option<u32>, InitialisationError> {
    if !value.is_finite()
        || !(0.0..=0x3_ffff_ffff_u64 as f64).contains(&value)
        || value.fract() != 0.0
    {
        return Err(InitialisationError::InvalidReadback {
            variable,
            value,
            reason: "packed ARINC word must have a 32-bit payload and two-bit status",
        });
    }
    let packed = value as u64;
    let payload = f64::from(f32::from_bits(packed as u32));
    if !payload.is_finite()
        || !(0.0..=f64::from(u32::MAX)).contains(&payload)
        || payload.fract() != 0.0
    {
        return Err(InitialisationError::InvalidReadback {
            variable,
            value,
            reason: "discrete ARINC payload must encode a non-negative integer as f32",
        });
    }
    Ok((packed >> 32 == 3).then_some(payload as u32))
}

/// Selects the absolute gear event rather than toggling an existing demand.
const fn gear_event(target: LandingGear) -> &'static str {
    match target {
        LandingGear::Up => "K:GEAR_UP",
        LandingGear::Down => "K:GEAR_DOWN",
    }
}

/// Checks one-based discrete bits against selection, physical locks and doors.
fn locks_ready(word: u32, target: LandingGear) -> bool {
    if word & DOORS_NOT_CLOSED != 0 {
        return false;
    }
    let selected_down = word & GEAR_SELECTED_DOWN != 0;
    match target {
        LandingGear::Up => !selected_down && word & GEARS_NOT_UPLOCKED == 0,
        LandingGear::Down => selected_down && word & GEARS_DOWNLOCKED == GEARS_DOWNLOCKED,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airspeed::CALIBRATED_AIRSPEED;
    use crate::testing::*;

    #[test]
    fn absolute_events_cover_both_gear_selections() {
        assert_eq!(gear_event(LandingGear::Up), "K:GEAR_UP");
        assert_eq!(gear_event(LandingGear::Down), "K:GEAR_DOWN");
    }

    #[test]
    fn decoder_reads_numeric_f32_payload_and_checks_status() {
        let word = (1 << 28) | (0b111 << 22) | (1 << 16);
        assert_eq!(
            decode_discrete_word(GEAR_VARIABLES[0], packed(word, 3)).unwrap(),
            Some(word)
        );
        for status in 0..3 {
            assert_eq!(
                decode_discrete_word(GEAR_VARIABLES[0], packed(word, status)).unwrap(),
                None
            );
        }
        for value in [
            -1.0,
            0.5,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            0x4_0000_0000_u64 as f64,
            u64::from(f32::NAN.to_bits()) as f64,
            u64::from(f32::INFINITY.to_bits()) as f64,
            u64::from((-1.0_f32).to_bits()) as f64,
            u64::from(0.5_f32.to_bits()) as f64,
            u64::from(4294967296.0_f32.to_bits()) as f64,
        ] {
            assert!(matches!(decode_discrete_word(GEAR_VARIABLES[0], value),
                Err(InitialisationError::InvalidReadback { variable, value: actual, .. })
                if variable == GEAR_VARIABLES[0] && (actual == value || (actual.is_nan() && value.is_nan()))));
        }
    }

    #[test]
    fn gear_completion_requires_selection_each_lock_and_closed_doors() {
        let down = (1 << 28) | (0b111 << 22);
        assert!(locks_ready(down, LandingGear::Down));
        assert!(!locks_ready(down, LandingGear::Up));
        assert!(locks_ready(0, LandingGear::Up));
        assert!(!locks_ready(0, LandingGear::Down));
        assert!(!locks_ready(down & !(1 << 28), LandingGear::Down));
        for bit in 22..25 {
            assert!(!locks_ready(down & !(1 << bit), LandingGear::Down));
        }
        for bit in 10..13 {
            assert!(!locks_ready(1 << bit, LandingGear::Up));
        }
        for bit in 16..19 {
            assert!(!locks_ready(down | (1 << bit), LandingGear::Down));
            assert!(!locks_ready(1 << bit, LandingGear::Up));
        }
    }

    #[test]
    fn gear_commands_require_both_ias_and_mach_within_the_operating_limits() {
        for (gear, event, maximum_ias, maximum_mach) in [
            (LandingGear::Up, "K:GEAR_UP", 220.0, 0.54),
            (LandingGear::Down, "K:GEAR_DOWN", 250.0, 0.60),
        ] {
            for (ias, mach, allowed) in [
                (-31.31658172607422, 0.05, false),
                (0.0, 0.0, true),
                (maximum_ias, maximum_mach, true),
                (maximum_ias + 0.001, maximum_mach, false),
                (maximum_ias, maximum_mach + 0.001, false),
            ] {
                let mut simulator = lever_simulator();
                simulator.set_reads(CALIBRATED_AIRSPEED, [ias]);
                simulator.set_reads(AIRSPEED_MACH, [mach]);
                let mut command = A32nxLandingGear::prepare(&mut simulator, gear, None).unwrap();
                command.observe(&mut simulator, false).unwrap();
                command.submit(&mut simulator).unwrap();
                assert_eq!(
                    simulator.writes_to(event),
                    allowed,
                    "{gear:?}: {ias} kt/M{mach}"
                );
                assert!(!simulator.writes_to(CALIBRATED_AIRSPEED));
            }
        }
    }

    #[test]
    fn gear_accepts_one_valid_complete_computer_without_combining_partial_locks() {
        for (first, second, down_ready, up_ready) in [
            (packed(DOWN, 0), packed(DOWN, 3), true, false),
            (packed(DOWN, 3), packed(DOWN, 1), true, false),
            (packed(DOWN, 2), packed(DOWN, 0), false, false),
            (
                packed(DOWN & !(1 << 22), 3),
                packed(DOWN & !(1 << 23), 3),
                false,
                false,
            ),
            (packed(0, 3), packed(0, 3), false, true),
            (packed(0, 0), packed(0, 3), false, true),
            (packed(0, 2), packed(0, 0), false, false),
            (packed(1 << 10, 3), packed(1 << 11, 3), false, false),
        ] {
            let mut simulator = lever_simulator();
            simulator.set_reads(GEAR_VARIABLES[0], [first; 2]);
            simulator.set_reads(GEAR_VARIABLES[1], [second; 2]);
            for (target, ready) in [(LandingGear::Down, down_ready), (LandingGear::Up, up_ready)] {
                let gear = A32nxLandingGear {
                    target,
                    permission: Permission::Allowed,
                };
                assert_eq!(gear.is_ready(&mut simulator).unwrap(), ready);
            }
            assert_eq!(simulator.operations.len(), 4);
            assert!(
                simulator
                    .operations
                    .iter()
                    .all(|operation| matches!(operation, Operation::Read { unit: None, .. }))
            );
        }
    }
}
