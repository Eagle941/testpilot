//! A32NX loading model, bounded payload solver and simulator submission.

use crate::InitialisationError;
use crate::configuration::{describe_deviation, read_native, within};
use testpilot_config::MassBalance;
use testpilot_core::Simulator;

/// Assumed body mass of one passenger, in kilograms.
const PAX_WEIGHT_KG: f64 = 84.0;
/// Minimum baggage mass per passenger, in kilograms.
const BAG_WEIGHT_KG: f64 = 20.0;
/// Empty aircraft mass, in kilograms.
const EMPTY_KG: f64 = 42500.0;
/// Empty aircraft longitudinal arm, in feet.
const EMPTY_ARM_FT: f64 = -9.42;
/// Longitudinal arm of the leading edge of the mean aerodynamic chord, in feet.
const LEMAC_FT: f64 = -5.383;
/// Mean aerodynamic chord length, in feet.
const MAC_FT: f64 = 13.464;
/// Maximum zero-fuel weight, in kilograms.
const MAX_ZFW_KG: f64 = 64300.0;
/// Maximum gross weight, in kilograms.
const MAX_GW_KG: f64 = 79000.0;
/// Fuel density used to convert tank gallons to kilograms.
const KG_PER_GALLON: f64 = 3.039075693483925;
/// Combined fuel tank capacity, in gallons.
const MAX_FUEL_GALLONS: f64 = 6267.0;
/// Combined passenger capacity of cabins A/B/C/D.
const MAX_PAX: u32 = 174;
/// Combined cargo hold capacity, in kilograms.
const MAX_CARGO_KG: f64 = 9435.0;
/// Tolerance for floating-point mass comparisons, in kilograms.
const EPS: f64 = 1e-7;
/// Tolerance for floating-point payload moment comparisons, in kilogram feet.
const MOMENT_EPS: f64 = 1e-6;
/// Passenger capacities of cabins A/B/C/D.
const PAX_CAPACITIES: [u32; 4] = [36, 42, 48, 48];
/// Longitudinal arms of cabins A/B/C/D, in feet.
const PAX_ARMS: [f64; 4] = [20.5, 1.5, -16.6, -35.6];
/// Cargo capacities ordered from the forward hold to the aft bulk hold, in kilograms.
const CARGO_CAPACITIES: [f64; 4] = [3402.0, 2426.0, 2110.0, 1497.0];
/// Cargo longitudinal arms ordered from the forward hold to the aft bulk hold, in feet.
const CARGO_ARMS: [f64; 4] = [17.3, -24.1, -34.1, -42.4];
/// Longitudinal arms of left/right auxiliary, left/right main and centre fuel tanks, in feet.
const FUEL_ARMS: [f64; 5] = [-16.9, -16.9, -8.0, -8.0, -4.5];

/// Inclusive ZFW and GW acceptance tolerance in kilograms.
const MASS_TOLERANCE: f64 = 100.0;
/// Inclusive gross-weight CG acceptance tolerance in percent MAC.
const CG_TOLERANCE: f64 = 0.01;
/// A native mass or balance observation, shared by readiness and timeout reporting.
struct MassCheck {
    /// Name from the configuration.
    field: &'static str,
    /// Native A32NX readback.
    variable: &'static str,
    /// Requested value in native units.
    target: f64,
    /// Inclusive distance from the target.
    tolerance: f64,
    /// Display unit in timeout diagnostics.
    unit: &'static str,
}

/// Each update reads current values, including when producing timeout diagnostics.
fn mass_checks(mass: MassBalance) -> [MassCheck; 3] {
    [
        MassCheck {
            field: "zfw",
            variable: "L:A32NX_AIRFRAME_ZFW",
            target: mass.zfw,
            tolerance: MASS_TOLERANCE,
            unit: "kg",
        },
        MassCheck {
            field: "gw",
            variable: "L:A32NX_AIRFRAME_GW",
            target: mass.gw,
            tolerance: MASS_TOLERANCE,
            unit: "kg",
        },
        MassCheck {
            field: "gwcg",
            variable: "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC",
            target: mass.gwcg,
            tolerance: CG_TOLERANCE,
            unit: "% MAC",
        },
    ]
}

/// Each configured mass or balance value is checked independently every frame.
#[derive(Debug)]
pub struct Readiness {
    /// In the same order as the native mass checks.
    pending: [bool; 3],
}

impl Readiness {
    /// Unconfigured mass and balance never block another group.
    pub fn new(target: Option<MassBalance>) -> Self {
        Self {
            pending: [target.is_some(); 3],
        }
    }

    /// Read every value even if an earlier one has not settled.
    pub fn observe(
        &mut self,
        simulator: &mut dyn Simulator,
        mass: MassBalance,
    ) -> Result<(), InitialisationError> {
        for (pending, check) in self.pending.iter_mut().zip(mass_checks(mass)) {
            *pending = !within(
                read_native(simulator, check.variable)?,
                check.target,
                check.tolerance,
            );
        }
        Ok(())
    }

    /// All three measurements must agree in the same frame.
    pub fn is_ready(&self) -> bool {
        !self.pending.contains(&true)
    }

    /// Preserve the file order in timeout reports.
    pub fn append_pending(&self, mass: MassBalance, fields: &mut Vec<&'static str>) {
        for (pending, check) in self.pending.into_iter().zip(mass_checks(mass)) {
            if pending {
                fields.push(check.field);
            }
        }
    }
}

/// Include fresh measurements or read errors at the deadline.
pub fn describe(simulator: &mut dyn Simulator, mass: MassBalance, output: &mut String) {
    for check in mass_checks(mass) {
        describe_deviation(
            output,
            check.field,
            check.target,
            read_native(simulator, check.variable),
            check.tolerance,
            check.unit,
        );
    }
}

/// One solved load, retained until the aircraft confirms the payload.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct A32nxLoading {
    /// Occupied-seat bitmasks in cabin order A through D.
    passenger_masks: [f64; 4],
    /// Hold loads in the same order as CARGO_ARMS.
    cargo_kg: [f64; 4],
    /// Tank quantities in the same order as FUEL_ARMS.
    fuel_gallons: [f64; 5],
    /// Expected zero-fuel weight in kg, before aircraft rounding.
    zfw: f64,
    /// Expected zero-fuel CG in percent MAC, independent of current fuel.
    zfw_cg: f64,
}

impl A32nxLoading {
    /// Reduced `calculate`: GW fixes fuel; its moment fixes the required payload moment.
    pub fn prepare(targets: MassBalance) -> Result<Self, InitialisationError> {
        let invalid = |reason| InitialisationError::InvalidLoadingTargets { targets, reason };
        let MassBalance { zfw, gw, gwcg } = targets;
        if ![zfw, gw, gwcg].into_iter().all(f64::is_finite) {
            return Err(invalid("all inputs must be finite"));
        }
        if !(EMPTY_KG..=MAX_ZFW_KG).contains(&zfw) {
            return Err(invalid("ZFW must be between 42500 and 64300 kg"));
        }
        if !(zfw..=MAX_GW_KG).contains(&gw) {
            return Err(invalid("GW must be at least ZFW and at most 79000 kg"));
        }
        if gw - zfw > MAX_FUEL_GALLONS * KG_PER_GALLON + EPS {
            return Err(invalid("GW - ZFW exceeds total fuel capacity"));
        }

        let fuel = Self::fuel_distribution(gw - zfw);
        let gross_moment = gw * (LEMAC_FT - MAC_FT * gwcg / 100.0);
        let zero_fuel_moment = gross_moment - Self::moment(&fuel, &FUEL_ARMS) * KG_PER_GALLON;
        let payload_moment = zero_fuel_moment - EMPTY_KG * EMPTY_ARM_FT;
        if !payload_moment.is_finite() {
            return Err(invalid(
                "CG is outside the numeric range of the aircraft model",
            ));
        }
        let (counts, cargo) = Self::solve_payload(zfw - EMPTY_KG, payload_moment)
            .ok_or_else(|| InitialisationError::UnreachableLoading { targets })?;
        Ok(Self {
            passenger_masks: counts.map(Self::seat_mask),
            cargo_kg: cargo,
            fuel_gallons: fuel,
            zfw,
            zfw_cg: (LEMAC_FT - zero_fuel_moment / zfw) * 100.0 / MAC_FT,
        })
    }

    /// The same native FLOAT64 values are written once and checked before boarding.
    fn payload_targets(&self) -> [(&'static str, f64); 10] {
        let [a, b, c, d] = self.passenger_masks;
        let [forward, container, baggage, bulk] = self.cargo_kg;
        [
            ("L:A32NX_WB_PER_PAX_WEIGHT", PAX_WEIGHT_KG),
            ("L:A32NX_WB_PER_BAG_WEIGHT", BAG_WEIGHT_KG),
            ("L:A32NX_PAX_A_DESIRED", a),
            ("L:A32NX_PAX_B_DESIRED", b),
            ("L:A32NX_PAX_C_DESIRED", c),
            ("L:A32NX_PAX_D_DESIRED", d),
            ("L:A32NX_CARGO_FWD_BAGGAGE_CONTAINER_DESIRED", forward),
            ("L:A32NX_CARGO_AFT_CONTAINER_DESIRED", container),
            ("L:A32NX_CARGO_AFT_BAGGAGE_DESIRED", baggage),
            ("L:A32NX_CARGO_AFT_BULK_LOOSE_DESIRED", bulk),
        ]
    }

    /// Leave fuel, rates and start flags untouched until the aircraft agrees.
    pub fn submit_payload(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
        for (variable, value) in self.payload_targets() {
            simulator
                .write(variable, value, None)
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }

    /// A32NX c395c8c05 computes desired gross CG with the fuel already aboard.
    /// Its airframe publishes desired ZFW to 1 kg and ZFW CG to 0.01% MAC.
    fn payload_checks(&self) -> impl Iterator<Item = (&'static str, f64)> {
        [
            ("L:A32NX_AIRFRAME_ZFW_DESIRED", self.zfw.round()),
            (
                "L:A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED",
                (self.zfw_cg * 100.0).round() / 100.0,
            ),
        ]
        .into_iter()
        .chain(self.payload_targets())
    }

    /// Read every expectation afresh. A missing LVAR can still appear before the deadline.
    pub fn payload_confirmed(
        &self,
        simulator: &mut dyn Simulator,
    ) -> Result<bool, InitialisationError> {
        for (variable, expected) in self.payload_checks() {
            match read_native(simulator, variable) {
                Ok(actual) if actual == expected => {}
                Ok(_) | Err(InitialisationError::MissingInterface { .. }) => return Ok(false),
                Err(error) => return Err(error),
            }
        }
        Ok(true)
    }

    /// Report all missing or overwritten targets without losing full-width seat masks.
    pub fn describe_payload(&self, simulator: &mut dyn Simulator, output: &mut String) {
        for (variable, expected) in self.payload_checks() {
            match read_native(simulator, variable) {
                Ok(actual) if actual == expected => {}
                Ok(actual) => output.push_str(&format!(
                    "\n  {variable}: expected={expected}, observed={actual}"
                )),
                Err(error) => output.push_str(&format!(
                    "\n  {variable}: expected={expected}, readback unavailable: {error}"
                )),
            }
        }
    }

    /// Set every fuel target and both rates before either start flag.
    pub fn start(&self, simulator: &mut dyn Simulator) -> Result<(), InitialisationError> {
        let [left_aux, right_aux, left_main, right_main, center] = self.fuel_gallons;
        let total: f64 = self.fuel_gallons.iter().sum();
        for (variable, value) in [
            ("L:A32NX_FUEL_LEFT_AUX_DESIRED", left_aux),
            ("L:A32NX_FUEL_RIGHT_AUX_DESIRED", right_aux),
            ("L:A32NX_FUEL_LEFT_MAIN_DESIRED", left_main),
            ("L:A32NX_FUEL_RIGHT_MAIN_DESIRED", right_main),
            ("L:A32NX_FUEL_CENTER_DESIRED", center),
            ("L:A32NX_FUEL_TOTAL_DESIRED", total),
            (
                "L:A32NX_FUEL_DESIRED_PERCENT",
                total / MAX_FUEL_GALLONS * 100.0,
            ),
            ("L:A32NX_BOARDING_RATE", 0.0),
            ("L:A32NX_EFB_REFUEL_RATE_SETTING", 2.0),
            ("L:A32NX_BOARDING_STARTED_BY_USR", 1.0),
            ("L:A32NX_REFUEL_STARTED_BY_USR", 1.0),
        ] {
            simulator
                .write(variable, value, None)
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }

    /// Allocates fuel to auxiliary, main and then centre tanks, returning gallons per tank.
    fn fuel_distribution(fuel_kg: f64) -> [f64; 5] {
        let mut remaining = fuel_kg / KG_PER_GALLON;
        let auxiliary = remaining.min(456.0);
        remaining -= auxiliary;
        let main = remaining.min(3632.0);
        remaining -= main;
        [
            auxiliary / 2.0,
            auxiliary / 2.0,
            main / 2.0,
            main / 2.0,
            remaining,
        ]
    }

    /// Sums each station's load multiplied by its longitudinal arm.
    fn moment<const N: usize>(loads: &[f64; N], arms: &[f64; N]) -> f64 {
        loads.iter().zip(arms).map(|(load, arm)| load * arm).sum()
    }

    /// Both station arrays are ordered from the most forward to the most aft arm.
    fn extreme_load(mut total: f64, capacities: &[f64; 4], forward: bool) -> [f64; 4] {
        let mut loads = [0.0; 4];
        for step in 0..4 {
            let i = if forward { step } else { 3 - step };
            loads[i] = total.min(capacities[i]);
            total -= loads[i];
        }
        loads
    }

    /// Distributes passengers across cabins A/B/C/D using the EFB proportions.
    fn efb_passengers(total: u32) -> [u32; 4] {
        let mut counts = [0; 4];
        let mut remaining = total;
        for i in (1..4).rev() {
            let percent = (PAX_CAPACITIES[i] * 100).div_ceil(MAX_PAX);
            counts[i] = (total * percent / 100).min(PAX_CAPACITIES[i]);
            remaining -= counts[i];
        }
        counts[0] = remaining;
        counts
    }

    /// Solves payload mass (kg) and longitudinal moment (kg ft) using integer passengers
    /// and continuously divisible cargo. Returns A/B/C/D counts and cargo station kg.
    ///
    /// Passenger total is the primary preference; cabin distribution is secondary.
    /// For each total, enumerate seats and let cargo supply the remaining moment.
    /// The aircraft's fixed capacities bound the search and its storage requirements.
    fn solve_payload(payload: f64, target_moment: f64) -> Option<([u32; 4], [f64; 4])> {
        // Start near the EFB estimate: one passenger plus their baggage per 104 kg.
        // Try every other total by distance from that estimate, lower totals first
        // on ties. The first feasible total wins even if another seats people more evenly.
        let preferred = (payload / (PAX_WEIGHT_KG + BAG_WEIGHT_KG))
            .round()
            .min(MAX_PAX as f64) as u32;
        let mut totals = std::array::from_fn::<_, 175, _>(|i| i as u32);
        totals.sort_unstable_by_key(|&n| (n.abs_diff(preferred), n));
        for total in totals {
            // Passenger mass fixes the remaining cargo mass, which already includes
            // baggage. Reject totals that overfill the holds or cannot carry all bags.
            let cargo_mass = payload - total as f64 * PAX_WEIGHT_KG;
            if !(-EPS..=MAX_CARGO_KG + EPS).contains(&cargo_mass)
                || cargo_mass + EPS < total as f64 * BAG_WEIGHT_KG
            {
                continue;
            }
            // Only absorb floating-point error at physical boundaries.
            let cargo_mass = cargo_mass.clamp(0.0, MAX_CARGO_KG);
            // Greedily filling aftmost/forwardmost holds gives the minimum/maximum
            // cargo moment for this mass. Every moment between them can be achieved
            // by blending the two loadings because cargo weights are continuous.
            let aft = Self::extreme_load(cargo_mass, &CARGO_CAPACITIES, false);
            let forward = Self::extreme_load(cargo_mass, &CARGO_CAPACITIES, true);
            let min_cargo = Self::moment(&aft, &CARGO_ARMS);
            let max_cargo = Self::moment(&forward, &CARGO_ARMS);
            // Combine the cargo limits with extreme cabin loadings to cheaply reject
            // impossible totals before enumerating seats. Passing this check is only
            // necessary: integer seating can still leave gaps in reachable moments.
            let pax_capacities = PAX_CAPACITIES.map(f64::from);
            let min_moment = PAX_WEIGHT_KG
                * Self::moment(
                    &Self::extreme_load(total as f64, &pax_capacities, false),
                    &PAX_ARMS,
                )
                + min_cargo;
            let max_moment = PAX_WEIGHT_KG
                * Self::moment(
                    &Self::extreme_load(total as f64, &pax_capacities, true),
                    &PAX_ARMS,
                )
                + max_cargo;
            if !(min_moment - MOMENT_EPS..=max_moment + MOMENT_EPS).contains(&target_moment) {
                continue;
            }

            let desired = Self::efb_passengers(total);
            let mut best: Option<(u32, [u32; 4], f64)> = None;
            // Enumerate A/B/C; D is the remainder. Lower bounds reserve enough seats
            // in later sections (B+C+D = 138, C+D = 96, D = 48); upper bounds respect
            // each section's capacity. This visits at most 37 * 43 * 49 combinations.
            for a in total.saturating_sub(138)..=36.min(total) {
                for b in (total - a).saturating_sub(96)..=42.min(total - a) {
                    for c in (total - a - b).saturating_sub(48)..=48.min(total - a - b) {
                        let counts = [a, b, c, total - a - b - c];
                        // Once the seats are fixed, cargo must supply exactly the
                        // target moment minus the passengers' contribution.
                        let cargo_moment = target_moment
                            - PAX_WEIGHT_KG * Self::moment(&counts.map(f64::from), &PAX_ARMS);
                        if !(min_cargo - MOMENT_EPS..=max_cargo + MOMENT_EPS)
                            .contains(&cargo_moment)
                        {
                            continue;
                        }
                        // Among feasible seatings at this total, favour the smallest
                        // sum of squared deviations from the EFB cabin distribution.
                        let score = counts
                            .iter()
                            .zip(desired)
                            .map(|(n, ideal)| n.abs_diff(ideal).pow(2))
                            .sum();
                        // Ascending enumeration retains the lexicographically first tie.
                        if best
                            .as_ref()
                            .is_none_or(|(previous, _, _)| score < *previous)
                        {
                            best = Some((score, counts, cargo_moment));
                        }
                    }
                }
            }
            if let Some((_, counts, cargo_moment)) = best {
                // Use the same blend fraction in every hold: total mass stays fixed,
                // each hold remains within capacity, and moment varies linearly.
                // A negligible span needs no blend; endpoint clamping absorbs only
                // the rounding error allowed by the moment feasibility checks above.
                let span = max_cargo - min_cargo;
                let fraction = if span <= MOMENT_EPS {
                    0.0
                } else {
                    (cargo_moment - min_cargo) / span
                }
                .clamp(0.0, 1.0);
                let cargo = std::array::from_fn(|i| aft[i] + fraction * (forward[i] - aft[i]));
                return Some((counts, cargo));
            }
        }
        // No passenger total and seating can meet both the mass and moment constraints.
        None
    }

    /// EFB BitFlags uses 31-bit words with a 32-bit stride; all masks fit exactly in f64.
    fn seat_mask(count: u32) -> f64 {
        (0..count)
            .map(|seat| 1_u64 << (seat + seat / 31))
            .sum::<u64>() as f64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::*;
    use std::time::Duration;
    use testpilot_core::AdapterError;

    // Forward fixtures independently reconstruct mass and CG from physical loads.
    fn targets(counts: [u32; 4], cargo: [f64; 4], fuel: [f64; 5]) -> MassBalance {
        let zfw = 42500.0 + counts.iter().sum::<u32>() as f64 * 84.0 + cargo.iter().sum::<f64>();
        let payload_moment = counts
            .iter()
            .zip([20.5, 1.5, -16.6, -35.6])
            .map(|(&n, arm)| n as f64 * 84.0 * arm)
            .sum::<f64>()
            + cargo
                .iter()
                .zip([17.3, -24.1, -34.1, -42.4])
                .map(|(m, arm)| m * arm)
                .sum::<f64>();
        let gw = zfw + fuel.iter().sum::<f64>() * 3.039075693483925;
        let fuel_moment = fuel
            .iter()
            .zip([-16.9, -16.9, -8.0, -8.0, -4.5])
            .map(|(volume, arm)| volume * 3.039075693483925 * arm)
            .sum::<f64>();
        let gwcg = (-5.383 - (-400350.0 + payload_moment + fuel_moment) / gw) * 100.0 / 13.464;
        MassBalance { zfw, gw, gwcg }
    }

    fn counts(load: &A32nxLoading) -> [u32; 4] {
        load.passenger_masks.map(|mask| (mask as u64).count_ones())
    }

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-7, "{actual} != {expected}");
    }

    fn verify(load: &A32nxLoading, requested: MassBalance) {
        let counts = counts(load);
        let cargo = load.cargo_kg;
        let fuel = load.fuel_gallons;
        let actual = targets(counts, cargo, fuel);
        close(actual.zfw, requested.zfw);
        close(actual.gw, requested.gw);
        close(actual.gwcg, requested.gwcg);
        assert!(cargo.iter().sum::<f64>() + 1e-7 >= counts.iter().sum::<u32>() as f64 * 20.0);
        for (n, capacity) in counts.into_iter().zip([36, 42, 48, 48]) {
            assert!(n <= capacity);
        }
        for (value, capacity) in cargo
            .into_iter()
            .zip([3402.0, 2426.0, 2110.0, 1497.0])
            .chain(fuel.into_iter().zip([228.0, 228.0, 1816.0, 1816.0, 2179.0]))
        {
            assert!(value.is_finite() && (0.0..=capacity + 1e-7).contains(&value));
        }
        close(load.zfw, actual.zfw);
        close(load.zfw_cg, targets(counts, cargo, [0.0; 5]).gwcg);
    }

    #[test]
    fn matches_python_calculator_examples_and_is_deterministic() {
        for (requested, expected_counts, expected_cargo, main) in [
            (
                MassBalance {
                    zfw: 50000.0,
                    gw: 56000.0,
                    gwcg: 30.5,
                },
                [14, 18, 20, 20],
                [873.6258759536895, 0.0, 0.0, 578.3741240463105],
                759.1422440817427,
            ),
            (
                MassBalance {
                    zfw: 60000.0,
                    gw: 65000.0,
                    gwcg: 25.0,
                },
                [32, 42, 47, 47],
                [
                    2862.752337259579,
                    0.0,
                    293.16509157087853,
                    232.0825711695427,
                ],
                594.6185367347856,
            ),
        ] {
            let load = A32nxLoading::prepare(requested).unwrap();
            assert_eq!(counts(&load), expected_counts);
            for (actual, expected) in load.cargo_kg.into_iter().zip(expected_cargo) {
                close(actual, expected);
            }
            for (actual, expected) in load
                .fuel_gallons
                .into_iter()
                .zip([228.0, 228.0, main, main, 0.0])
            {
                close(actual, expected);
            }
            verify(&load, requested);
            assert_eq!(load, A32nxLoading::prepare(requested).unwrap());
        }
    }

    #[test]
    fn conserves_mass_and_cg_across_all_fuel_stages_and_boundaries() {
        for expected_fuel in [
            [0.0; 5],
            [100.0, 100.0, 0.0, 0.0, 0.0],
            [227.9995, 227.9995, 0.0, 0.0, 0.0],
            [228.0, 228.0, 0.0, 0.0, 0.0],
            [228.0, 228.0, 0.0005, 0.0005, 0.0],
            [228.0, 228.0, 1000.0, 1000.0, 0.0],
            [228.0, 228.0, 1815.9995, 1815.9995, 0.0],
            [228.0, 228.0, 1816.0, 1816.0, 0.0],
            [228.0, 228.0, 1816.0, 1816.0, 0.001],
            [228.0, 228.0, 1816.0, 1816.0, 1500.0],
            [228.0, 228.0, 1816.0, 1816.0, 2179.0],
        ] {
            let requested = targets(
                [15, 18, 20, 20],
                [400.0, 500.0, 300.0, 300.0],
                expected_fuel,
            );
            let load = A32nxLoading::prepare(requested).unwrap();
            verify(&load, requested);
            for (actual, expected) in load.fuel_gallons.into_iter().zip(expected_fuel) {
                close(actual, expected);
            }
        }
    }

    #[test]
    fn handles_empty_aircraft_baggage_constraints_cg_constraints_and_full_cabin() {
        for (pax, cargo, expected_counts) in [
            ([0; 4], [0.0; 4], [0; 4]),
            // EFB rounding prefers one passenger, but the payload cannot fit one.
            ([0; 4], [60.0, 0.0, 0.0, 0.0], [0; 4]),
            // CG forces a lower count than the preferred 72 passengers.
            ([36, 14, 0, 0], [3300.0, 0.0, 0.0, 0.0], [36, 14, 0, 0]),
            (
                [36, 42, 48, 48],
                [2400.0, 2400.0, 1500.0, 884.0],
                [36, 42, 48, 48],
            ),
        ] {
            let requested = targets(pax, cargo, [0.0; 5]);
            let load = A32nxLoading::prepare(requested).unwrap();
            verify(&load, requested);
            assert_eq!(counts(&load), expected_counts);
        }
        let mut requested = targets([36, 42, 48, 48], [2400.0, 2400.0, 1500.0, 884.0], [0.0; 5]);
        let fuel = A32nxLoading::fuel_distribution(79000.0 - requested.zfw);
        requested = targets([36, 42, 48, 48], [2400.0, 2400.0, 1500.0, 884.0], fuel);
        close(requested.gw, 79000.0);
        verify(&A32nxLoading::prepare(requested).unwrap(), requested);
    }

    #[test]
    fn reported_99_passenger_load_has_a_distinct_zero_fuel_cg() {
        let requested = MassBalance {
            zfw: 52814.0,
            gw: 55347.0,
            gwcg: 40.0,
        };
        let load = A32nxLoading::prepare(requested).unwrap();
        verify(&load, requested);
        assert_eq!(counts(&load), [20, 24, 27, 28]);
        close(load.cargo_kg.iter().sum(), 1998.0);
        close(
            load.fuel_gallons.iter().sum::<f64>() * KG_PER_GALLON,
            2533.0,
        );
        close(load.zfw_cg, 39.25172084619571);
        let mut sim = FakeSimulator::new(Duration::ZERO);
        load.submit_payload(&mut sim).unwrap();
        payload_observations(&mut sim, 52814.0, 39.25);
        sim.clear_operations();
        assert!(load.payload_confirmed(&mut sim).unwrap());
        assert_eq!(sim.operations.len(), 12);
        assert!(
            sim.operations
                .iter()
                .all(|op| matches!(op, Operation::Read { unit: None, .. }))
        );
    }

    #[test]
    fn confirmation_requires_both_airframe_outputs_and_every_payload_input() {
        let load = A32nxLoading::prepare(TARGETS.mass_balance.unwrap()).unwrap();
        let mut sim = FakeSimulator::new(Duration::ZERO);
        load.submit_payload(&mut sim).unwrap();
        for (variable, observed) in [
            ("L:A32NX_AIRFRAME_ZFW_DESIRED", 59999.0),
            ("L:A32NX_AIRFRAME_ZFW_CG_PERCENT_MAC_DESIRED", 23.93),
            ("L:A32NX_WB_PER_PAX_WEIGHT", 0.0),
            ("L:A32NX_WB_PER_BAG_WEIGHT", 19.0),
            ("L:A32NX_PAX_A_DESIRED", 0.0),
            ("L:A32NX_PAX_B_DESIRED", 0.0),
            ("L:A32NX_PAX_C_DESIRED", 0.0),
            ("L:A32NX_PAX_D_DESIRED", 0.0),
            ("L:A32NX_CARGO_FWD_BAGGAGE_CONTAINER_DESIRED", 2863.0),
            ("L:A32NX_CARGO_AFT_CONTAINER_DESIRED", 1.0),
            ("L:A32NX_CARGO_AFT_BAGGAGE_DESIRED", 293.0),
            ("L:A32NX_CARGO_AFT_BULK_LOOSE_DESIRED", 232.0),
        ] {
            payload_observations(&mut sim, 60000.0, 23.94);
            sim.set_reads(variable, [observed]);
            assert!(!load.payload_confirmed(&mut sim).unwrap(), "{variable}");
        }
    }

    #[test]
    fn confirmation_waits_for_missing_variables_but_rejects_invalid_samples() {
        let load = A32nxLoading::prepare(TARGETS.mass_balance.unwrap()).unwrap();
        let mut sim = FakeSimulator::new(Duration::ZERO);
        assert!(!load.payload_confirmed(&mut sim).unwrap());
        sim.set_reads("L:A32NX_AIRFRAME_ZFW_DESIRED", [f64::NAN]);
        assert!(matches!(
            load.payload_confirmed(&mut sim),
            Err(InitialisationError::Readback(
                AdapterError::NonFiniteRead { .. }
            ))
        ));
        assert!(write_operations(&sim).is_empty());
    }

    #[test]
    fn reported_loading_demand_includes_the_missing_165_passengers() {
        let requested = MassBalance {
            zfw: 59745.0,
            gw: 67624.0,
            gwcg: 29.99,
        };
        let load = A32nxLoading::prepare(requested).unwrap();
        assert_eq!(counts(&load).iter().sum::<u32>(), 165);
        assert!(
            load.passenger_masks
                .into_iter()
                .all(|mask| mask > i32::MAX as f64)
        );
        close(load.cargo_kg.iter().sum(), 3385.0);
        let fuel_kg = load.fuel_gallons.iter().sum::<f64>() * KG_PER_GALLON;
        close(fuel_kg, 7879.0);
        // The reported weights are the solved cargo and fuel with zero passengers.
        close(EMPTY_KG + load.cargo_kg.iter().sum::<f64>(), 45885.0);
        close(45885.0 + fuel_kg, 53764.0);
        verify(&load, requested);
    }

    #[test]
    fn seat_masks_skip_bit_31_and_remain_exact_as_f64() {
        for (count, expected) in [
            (0, 0),
            (1, 1),
            (31, (1_u64 << 31) - 1),
            (32, (1_u64 << 32) + (1 << 31) - 1),
            (48, (1_u64 << 49) - (1 << 31) - 1),
        ] {
            let mask = A32nxLoading::seat_mask(count);
            assert_eq!(mask as u64, expected);
            assert_eq!((mask as u64).count_ones(), count);
            assert_eq!((mask as u64) & (1 << 31), 0);
        }
    }

    #[test]
    fn rejects_invalid_and_unreachable_targets() {
        let base = MassBalance {
            zfw: 50000.0,
            gw: 56000.0,
            gwcg: 30.5,
        };
        for requested in [
            MassBalance {
                zfw: 42499.0,
                ..base
            },
            MassBalance {
                zfw: 64301.0,
                gw: 65000.0,
                ..base
            },
            MassBalance {
                gw: 49999.0,
                ..base
            },
            MassBalance {
                gw: 79001.0,
                ..base
            },
            MassBalance {
                gw: 70000.0,
                ..base
            },
            MassBalance {
                gwcg: f64::MAX,
                ..base
            },
        ]
        .into_iter()
        .chain(
            [f64::NAN, f64::INFINITY, f64::NEG_INFINITY]
                .into_iter()
                .flat_map(|value| {
                    [
                        MassBalance { zfw: value, ..base },
                        MassBalance { gw: value, ..base },
                        MassBalance {
                            gwcg: value,
                            ..base
                        },
                    ]
                }),
        ) {
            assert!(matches!(
                A32nxLoading::prepare(requested),
                Err(InitialisationError::InvalidLoadingTargets { .. })
            ));
        }
        for requested in [
            MassBalance { gwcg: 99.0, ..base },
            MassBalance {
                gwcg: -99.0,
                ..base
            },
            MassBalance {
                zfw: 42500.0,
                gw: 42500.0,
                gwcg: 30.0,
            },
        ] {
            assert!(matches!(
                A32nxLoading::prepare(requested),
                Err(InitialisationError::UnreachableLoading { .. })
            ));
        }
    }

    fn loading() -> A32nxLoading {
        A32nxLoading {
            passenger_masks: [1.0, 2.0, 3.0, 4.0],
            cargo_kg: [5.0, 6.0, 7.0, 8.0],
            fuel_gallons: [9.0, 10.0, 11.0, 12.0, 13.0],
            zfw: 42946.0,
            zfw_cg: 30.0,
        }
    }

    const EXPECTED: [(&str, f64); 21] = [
        ("L:A32NX_WB_PER_PAX_WEIGHT", 84.0),
        ("L:A32NX_WB_PER_BAG_WEIGHT", 20.0),
        ("L:A32NX_PAX_A_DESIRED", 1.0),
        ("L:A32NX_PAX_B_DESIRED", 2.0),
        ("L:A32NX_PAX_C_DESIRED", 3.0),
        ("L:A32NX_PAX_D_DESIRED", 4.0),
        ("L:A32NX_CARGO_FWD_BAGGAGE_CONTAINER_DESIRED", 5.0),
        ("L:A32NX_CARGO_AFT_CONTAINER_DESIRED", 6.0),
        ("L:A32NX_CARGO_AFT_BAGGAGE_DESIRED", 7.0),
        ("L:A32NX_CARGO_AFT_BULK_LOOSE_DESIRED", 8.0),
        ("L:A32NX_FUEL_LEFT_AUX_DESIRED", 9.0),
        ("L:A32NX_FUEL_RIGHT_AUX_DESIRED", 10.0),
        ("L:A32NX_FUEL_LEFT_MAIN_DESIRED", 11.0),
        ("L:A32NX_FUEL_RIGHT_MAIN_DESIRED", 12.0),
        ("L:A32NX_FUEL_CENTER_DESIRED", 13.0),
        ("L:A32NX_FUEL_TOTAL_DESIRED", 55.0),
        ("L:A32NX_FUEL_DESIRED_PERCENT", 55.0 / 6267.0 * 100.0),
        ("L:A32NX_BOARDING_RATE", 0.0),
        ("L:A32NX_EFB_REFUEL_RATE_SETTING", 2.0),
        ("L:A32NX_BOARDING_STARTED_BY_USR", 1.0),
        ("L:A32NX_REFUEL_STARTED_BY_USR", 1.0),
    ];

    #[test]
    fn submits_all_desired_values_before_rates_and_start_requests() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        let load = loading();
        load.submit_payload(&mut simulator).unwrap();
        assert_eq!(simulator.operations.len(), 10);
        load.start(&mut simulator).unwrap();
        let writes: Vec<_> = simulator
            .operations
            .iter()
            .map(|op| match op {
                Operation::Write { variable, value } => (variable.as_str(), *value),
                _ => panic!("unexpected simulator read"),
            })
            .collect();
        assert_eq!(writes, EXPECTED);
        assert!(simulator.write_units.iter().all(|(_, unit)| unit.is_none()));
    }

    #[test]
    fn each_write_failure_stops_submission_and_preserves_variable_context() {
        for (index, (expected_variable, expected_value)) in EXPECTED.iter().enumerate() {
            let mut simulator = FakeSimulator::new(Duration::ZERO);
            simulator
                .failures
                .push(Failure::Write((*expected_variable).to_owned()));
            let load = loading();
            let error = load
                .submit_payload(&mut simulator)
                .and_then(|()| load.start(&mut simulator))
                .unwrap_err();
            match error {
                InitialisationError::Submit(AdapterError::WriteFailed { variable, value }) => {
                    assert_eq!(variable, *expected_variable);
                    assert_eq!(value, *expected_value);
                }
                error => panic!("unexpected error: {error}"),
            }
            assert_eq!(simulator.operations.len(), index + 1);
        }
    }

    #[test]
    fn a32nx_readiness_reads_fresh_actual_values_in_native_units_without_writes() {
        let mut simulator = FakeSimulator::new(Duration::ZERO);
        simulator.queue_reads("L:A32NX_AIRFRAME_ZFW", [60000.0, 60100.0]);
        simulator.queue_reads("L:A32NX_AIRFRAME_GW", [65000.0, 65100.0]);
        simulator.queue_reads("L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC", [25.0, 25.01]);
        let mut readiness = Readiness::new(TARGETS.mass_balance);
        for _ in 0..2 {
            simulator.clear_operations();
            readiness
                .observe(&mut simulator, TARGETS.mass_balance.unwrap())
                .unwrap();
            assert!(readiness.is_ready());
            assert_eq!(
                simulator.operations,
                [
                    "L:A32NX_AIRFRAME_ZFW",
                    "L:A32NX_AIRFRAME_GW",
                    "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC",
                ]
                .map(|variable| Operation::Read {
                    variable: variable.to_owned(),
                    unit: None,
                })
            );
        }
    }

    #[test]
    fn a32nx_readback_reports_each_failed_variable_and_stops_reading() {
        let variables = [
            "L:A32NX_AIRFRAME_ZFW",
            "L:A32NX_AIRFRAME_GW",
            "L:A32NX_AIRFRAME_GW_CG_PERCENT_MAC",
        ];
        for (failed_index, failed_variable) in variables.iter().enumerate() {
            // None exercises an SDK read failure; non-finite values exercise
            // the SimulatorAdapter finite-value contract used by MsfsSimulator.
            for invalid in [
                None,
                Some(f64::NAN),
                Some(f64::INFINITY),
                Some(f64::NEG_INFINITY),
            ] {
                let mut simulator = FakeSimulator::new(Duration::ZERO);
                for (variable, actual) in variables.into_iter().zip([60000.0, 65000.0, 25.0]) {
                    let value = if variable == *failed_variable {
                        invalid.unwrap_or(actual)
                    } else {
                        actual
                    };
                    simulator.queue_reads(variable, [value]);
                }
                if invalid.is_none() {
                    simulator
                        .failures
                        .push(Failure::Read((*failed_variable).to_owned()));
                }
                let error = Readiness::new(TARGETS.mass_balance)
                    .observe(&mut simulator, TARGETS.mass_balance.unwrap())
                    .unwrap_err();
                match (invalid, error) {
                    (
                        None,
                        InitialisationError::Readback(AdapterError::ReadFailed { variable }),
                    )
                    | (
                        Some(_),
                        InitialisationError::Readback(AdapterError::NonFiniteRead {
                            variable, ..
                        }),
                    ) => {
                        assert_eq!(variable, *failed_variable);
                    }
                    unexpected => panic!("unexpected readback error: {unexpected:?}"),
                }
                assert_eq!(simulator.operations.len(), failed_index + 1);
            }
        }
    }
}
