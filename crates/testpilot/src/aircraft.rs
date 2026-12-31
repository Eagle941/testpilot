use std::time::Duration;

use testpilot_a32nx as a32nx;
use testpilot_config::InitialisationConfig;
use testpilot_core::{AdapterError, Aircraft, Progress, Simulator};

/// One setup selected on arming, independent of the aircraft's concrete error type.
pub type SelectedAircraft = Box<dyn Aircraft<Error = anyhow::Error>>;

/// Select an integration only when the configuration requests setup.
pub fn detect(
    simulator: &mut dyn Simulator,
    targets: Option<InitialisationConfig>,
    now: Duration,
) -> Result<Option<SelectedAircraft>, AdapterError> {
    let Some(targets) = targets else {
        return Ok(None);
    };
    if a32nx::supported(simulator)? {
        return Ok(Some(Box::new(Integration(a32nx::Setup::new(targets, now)))));
    }
    println!("TESTPILOT: skipping setup for unsupported or unidentified aircraft");
    Ok(None)
}

/// Convert an aircraft's errors only at the gauge boundary.
struct Integration<A>(A);

impl<A: Aircraft> Aircraft for Integration<A>
where
    A::Error: Into<anyhow::Error>,
{
    type Error = anyhow::Error;

    fn update(&mut self, simulator: &mut dyn Simulator, now: Duration) -> anyhow::Result<Progress> {
        self.0.update(simulator, now).map_err(Into::into)
    }

    fn release(&mut self, simulator: &mut dyn Simulator) -> Result<(), AdapterError> {
        self.0.release(simulator)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use testpilot_a32nx::testing::FakeSimulator;

    struct OtherAircraft;

    #[derive(Debug, thiserror::Error)]
    #[error("setup failed at {0:?}")]
    struct SetupFailure(Duration);

    impl Aircraft for OtherAircraft {
        type Error = SetupFailure;

        fn update(
            &mut self,
            _: &mut dyn Simulator,
            now: Duration,
        ) -> Result<Progress, Self::Error> {
            Err(SetupFailure(now))
        }

        fn release(&mut self, _: &mut dyn Simulator) -> Result<(), AdapterError> {
            Ok(())
        }
    }

    #[test]
    fn another_aircraft_preserves_its_own_error_and_receives_the_gauge_timestamp() {
        let mut aircraft: SelectedAircraft = Box::new(Integration(OtherAircraft));
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        let now = Duration::from_secs(12);
        let error = aircraft.update(&mut simulator, now).unwrap_err();
        assert_eq!(error.downcast_ref::<SetupFailure>().unwrap().0, now);
        aircraft.release(&mut simulator).unwrap();
    }
}
