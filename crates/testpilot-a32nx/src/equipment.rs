//! Configured trim, high-lift devices and landing gear.
//!
//! Each setting prepares its fixed demand once, observes any operating limits
//! before the write, then checks actual state after the command. The split
//! between surface and gear submission preserves simulator event order.

use crate::{
    InitialisationError,
    air_data::Speeds,
    flaps::A32nxFlaps,
    landing_gear::A32nxLandingGear,
    ths::{self, A32nxThs},
};
use testpilot_config::InitialisationConfig;
use testpilot_core::Simulator;

/// Equipment demands and the last completed readback for each group.
#[derive(Debug)]
pub struct Equipment {
    /// Validated fixed demands, prepared once before loading.
    trim: Option<A32nxThs>,
    /// Absolute lever selection.
    flaps: Option<A32nxFlaps>,
    /// Gear selection with its current operating limits.
    gear: Option<A32nxLandingGear>,
    /// Standalone trim has yet to reach its target.
    trim_pending: bool,
    /// Either surface assembly may still be moving.
    flaps_pending: bool,
    /// Restrict IAS until the preceding update confirmed the locks.
    gear_pending: bool,
}

impl Equipment {
    /// Initially every requested setting is waiting.
    pub fn new(targets: &InitialisationConfig) -> Self {
        Self {
            trim: None,
            flaps: None,
            gear: None,
            trim_pending: targets.ths.is_some(),
            flaps_pending: targets.flaps.is_some(),
            gear_pending: targets.landing_gear.is_some(),
        }
    }

    /// Establish shared gear and trim interfaces before computing loading demands.
    pub fn validate_interfaces(
        &mut self,
        sim: &mut dyn Simulator,
        targets: &InitialisationConfig,
        flight_setup: bool,
    ) -> Result<(), InitialisationError> {
        self.gear = targets
            .landing_gear
            .map(|gear| A32nxLandingGear::prepare(sim, gear, targets.calibrated_airspeed))
            .transpose()?;
        if targets.ths.is_some() || flight_setup {
            ths::validate_interface(sim)?;
        }
        Ok(())
    }

    /// Validate fixed surface commands before any loading or repositioning write.
    pub fn prepare(
        &mut self,
        sim: &mut dyn Simulator,
        targets: &InitialisationConfig,
        flight_setup: bool,
    ) -> Result<(), InitialisationError> {
        self.trim = targets
            .ths
            .map(|target| A32nxThs::prepare(target, flight_setup))
            .transpose()?;
        self.flaps = targets
            .flaps
            .map(|detent| A32nxFlaps::prepare(sim, detent))
            .transpose()?;
        Ok(())
    }

    /// Reuse gear IAS and Mach for the speed ramp when both are requested.
    pub fn observe(
        &mut self,
        sim: &mut dyn Simulator,
        airborne_checked: bool,
    ) -> Result<Option<Speeds>, InitialisationError> {
        self.gear
            .as_mut()
            .map(|gear| gear.observe(sim, airborne_checked))
            .transpose()
    }

    /// The speed controller uses the previous completed lock observation.
    pub fn gear_pending(&self) -> bool {
        self.gear_pending
    }

    /// Trim and flaps precede direct attitude and altitude demands.
    pub fn submit_surfaces(
        &self,
        sim: &mut dyn Simulator,
        initial_ramp: bool,
    ) -> Result<(), InitialisationError> {
        if let Some(trim) = &self.trim {
            trim.submit(sim, initial_ramp)?;
        }
        if let Some(flaps) = &self.flaps {
            flaps.submit(sim)?;
        }
        Ok(())
    }

    /// Submit the speed-gated gear event after positioning and before thrust.
    pub fn submit_gear(&self, sim: &mut dyn Simulator) -> Result<(), InitialisationError> {
        if let Some(gear) = &self.gear {
            gear.submit(sim)?;
        }
        Ok(())
    }

    /// Use fresh post-command readbacks even when another group is waiting.
    pub fn check_readiness(&mut self, sim: &mut dyn Simulator) -> Result<(), InitialisationError> {
        if let Some(trim) = &self.trim {
            self.trim_pending = !trim.is_ready(sim)?;
        }
        if let Some(flaps) = &self.flaps {
            self.flaps_pending = !flaps.is_ready(sim)?;
        }
        if let Some(gear) = &self.gear {
            self.gear_pending = !gear.is_ready(sim)?;
        }
        Ok(())
    }

    /// Only standalone trim or an active seed has a fixed target to diagnose.
    pub fn describe(
        sim: &mut dyn Simulator,
        targets: &InitialisationConfig,
        natural_flight: bool,
        output: &mut String,
    ) {
        if let Some(target) = targets.ths
            && !natural_flight
        {
            ths::describe(sim, target, output);
        }
    }

    /// Equipment must settle before airspeed verification can accumulate.
    pub fn is_ready(&self) -> bool {
        !self.trim_pending && !self.flaps_pending && !self.gear_pending
    }

    /// Convert the last observations to configuration names only for timeouts.
    pub fn append_pending(&self, fields: &mut Vec<&'static str>) {
        if self.trim_pending {
            fields.push("ths");
        }
        if self.flaps_pending {
            fields.push("flaps");
        }
        if self.gear_pending {
            fields.push("landing_gear");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air_data::CALIBRATED_AIRSPEED;
    use crate::landing_gear::{GEAR_VARIABLES, SIM_ON_GROUND};
    use crate::testing::*;
    use testpilot_config::LandingGear;

    #[test]
    fn only_ground_contact_prevents_accepting_already_retracted_gear() {
        let targets = InitialisationConfig {
            landing_gear: Some(LandingGear::Up),
            ..Default::default()
        };
        let mut sim = lever_simulator();
        let mut equipment = Equipment::new(&targets);
        equipment
            .validate_interfaces(&mut sim, &targets, false)
            .unwrap();
        equipment.prepare(&mut sim, &targets, false).unwrap();
        for variable in GEAR_VARIABLES {
            sim.set_reads(variable, [packed(0, 3); 3]);
        }
        sim.set_reads(SIM_ON_GROUND, [1.0, 0.0, 0.0]);
        for (knots, command, ready) in [
            (150.0, false, false),
            (240.0, false, true),
            (150.0, true, true),
        ] {
            sim.clear_operations();
            sim.set_reads(CALIBRATED_AIRSPEED, [knots]);
            assert_eq!(
                equipment
                    .observe(&mut sim, false)
                    .unwrap()
                    .unwrap()
                    .indicated,
                knots
            );
            equipment.submit_gear(&mut sim).unwrap();
            assert_eq!(sim.writes_to("K:GEAR_UP"), command);
            equipment.check_readiness(&mut sim).unwrap();
            assert_eq!(equipment.is_ready(), ready);
            assert_eq!(equipment.gear_pending(), !ready);
        }
    }
}
