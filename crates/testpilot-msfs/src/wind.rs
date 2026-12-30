//! Uniform wind injection through the legacy MSFS atmosphere callback.
//!
//! [`write_wind`] stores the latest replay command, converting north/east/down
//! in m/s to east/up/north in ft/s. MSFS can request a batch of atmosphere
//! points between gauge updates or during an SDK call. For each valid batch,
//! the callback preserves each point's air density and applies the same wind
//! vector to every point.
//!
//! The following batch has two points. Air density is in slugs/ft³ and the
//! replay command is already in east/up/north order.
//!
//! ```text
//! Point    Input density    Output density    Output wind (ft/s)
//!     0            0.002             0.002    [8, -4, 2]
//!     1            0.001             0.001    [8, -4, 2]
//! ```
//!
//! If the next batch has densities `[0.0015, NaN]`, both points get calm wind
//! and the first density from the last valid batch (`0.002`). If the output
//! buffers themselves are unsafe to write, the callback leaves them untouched.
//!
//! The callback replaces native wind even while replay is idle. It holds the
//! first wind sample during initialisation and supplies calm air while idle
//! or during runs without wind inputs.
//! Nonzero commands require a valid, nonempty batch first.
//!
//! The first callback fault clears the command and blocks nonzero wind until
//! the module reloads. The gauge checks [`atmosphere_fault`] before the next
//! update to report the fault and disable replay.

use std::cell::Cell;
use std::mem::MaybeUninit;
use std::ops::Range;
use std::slice;
use std::time::Duration;

use crate::SimulatorError;
use crate::error::CallbackError;
use testpilot_config::WIND_AXES;

/// Sea-level fallback until the first valid density arrives, in slugs/ft³.
const EMERGENCY_DENSITY: f32 = 0.002_376_9;

/// Only a working callback can hold a nonzero command.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Status {
    /// Waiting for the first nonempty batch.
    Waiting,
    /// Published east/up/north vector in feet per second.
    Ready([f32; 3]),
    /// The first fault persists until the module unloads.
    Faulted(CallbackError),
}

/// Copied in and out of the cell without holding a borrow across simulator calls.
#[derive(Clone, Copy, Debug)]
struct State {
    /// Availability and current command.
    status: Status,
    /// The next batch may have a different number of points. Keep one
    /// fallback density from the first point of the last good batch.
    cached_density: f32,
    /// Last successful output and counters for the gauge to inspect.
    activity: Activity,
}

impl Default for State {
    fn default() -> Self {
        Self {
            status: Status::Waiting,
            cached_density: EMERGENCY_DENSITY,
            activity: Activity::default(),
        }
    }
}

impl State {
    /// Preserve each point's density and give every point the same wind.
    fn fill_batch(&mut self, mut batch: Batch<'_>) {
        match batch.copy_densities() {
            Ok(first) => {
                self.cached_density = first;
                if matches!(self.status, Status::Waiting) {
                    self.status = Status::Ready([0.0; 3]);
                }
            }
            Err(error) => {
                // A bad point can leave a partial copy. Give MSFS a complete,
                // consistent batch even when the input cannot be used.
                self.fail(error);
                batch.fill_density(self.cached_density);
            }
        }
        // After a fault, valid batches still pass through their densities.
        // Wind stays calm until the module reloads.
        if let (Status::Ready(command), Ok(records)) = (self.status, batch.records) {
            batch.fill_wind(command);
            self.activity.batches += 1;
            self.activity.points = batch.winds.len();
            self.activity.stride = records.stride;
            self.activity.output = command;
        } else {
            batch.fill_wind([0.0; 3]);
        }
    }

    /// Reading the fault never clears it, even after cleanup.
    fn fault(&self) -> Option<CallbackError> {
        match self.status {
            Status::Faulted(error) => Some(error),
            _ => None,
        }
    }

    /// Latch the first error and immediately discard any published command.
    fn fail(&mut self, error: CallbackError) {
        if !matches!(self.status, Status::Faulted(_)) {
            self.status = Status::Faulted(error);
        }
    }
}

thread_local! {
    /// The gauge publishes wind commands through `write_wind`, while MSFS
    /// invokes the atmosphere callback independently. The callback has no
    /// context argument through which we could pass the simulator state.
    ///
    /// Both entry points run on the same thread in our WASM build, so they
    /// access the same thread-local state. This allows us to use `Cell` for
    /// safe mutation without locking or unsafe global access. An ordinary
    /// shared static would require `Sync`, which `Cell` does not implement.
    ///
    /// This design relies on both entry points remaining on the same thread.
    static WIND: Cell<State> = Cell::new(State::default());
}

/// Check for callback failure.
pub fn atmosphere_fault() -> Option<CallbackError> {
    WIND.get().fault()
}

/// No logging, retained pointers or extra passes over MSFS buffers in the callback.
#[derive(Clone, Copy, Debug, Default)]
struct Activity {
    /// All invocations, including empty and rejected ones.
    calls: u64,
    /// Valid, nonempty batches written before any fault.
    batches: u64,
    /// Size of the last valid batch.
    points: usize,
    /// Byte spacing of the records in the last valid batch.
    stride: usize,
    /// East/up/north in ft/s actually supplied to that batch.
    output: [f32; 3],
}

/// Gauge-side reporting. Use the existing simulator clock read, even during
/// initialisation when the held command may go many frames without a write.
#[derive(Default)]
pub struct Diagnostics {
    /// The simulator clock is read through a shared reference.
    last: Cell<Option<Report>>,
}

/// Baseline for distinguishing new output from an old batch with the same wind.
#[derive(Clone, Copy)]
struct Report {
    /// Simulator time of the last log line.
    at: Duration,
    /// Total callback invocations at that time.
    calls: u64,
    /// Valid nonempty batches at that time.
    batches: u64,
    /// Include one final report after the wind returns to calm.
    active: bool,
}

impl Diagnostics {
    /// Announce callback availability and the start of wind injection promptly.
    /// Sample continuing activity once per simulator second.
    pub fn report(&self, now: Duration) {
        let state = WIND.get();
        let Activity {
            calls,
            batches,
            points,
            stride,
            output,
        } = state.activity;
        let command = match state.status {
            Status::Waiting => [0.0; 3],
            Status::Ready(command) => command,
            Status::Faulted(_) => return, // Reported once by the gauge.
        };
        let active = command != [0.0; 3];
        let last = self.last.get();
        if let Some(previous) = last {
            let first_call = previous.calls == 0 && calls > 0;
            let first_batch = previous.batches == 0 && batches > 0;
            let started = active && !previous.active;
            let due = now < previous.at || now - previous.at >= Duration::from_secs(1);
            let periodic = due && (active || previous.active);
            if !(first_call || first_batch || started || periodic) {
                return;
            }
        }
        self.last.set(Some(Report {
            at: now,
            calls,
            batches,
            active,
        }));
        if batches == 0 {
            println!(
                "TESTPILOT: wind waiting for nonempty process_atmosphere_points_callback, calls={calls}"
            );
            return;
        }
        let new_batches = batches - last.map_or(0, |previous| previous.batches);
        println!(
            "TESTPILOT: wind sim_time={:.3}s process_atmosphere_points_callback calls={calls} new_batches={new_batches} \
             last_points={points} stride={stride} density[0]={:.7} slugs/ft^3 \
             E/U/N (ft/s) command={command:.3?} last_output={output:.3?}",
            now.as_secs_f64(),
            state.cached_density
        );
    }
}

/// Replace the entire vector only after all north/east/down components in m/s
/// convert successfully. Clearing always works, even before the first callback.
pub(crate) fn write_wind(wind: [f32; 3]) -> Result<(), SimulatorError> {
    let mut state = WIND.get();
    if wind == [0.0; 3] {
        if let Status::Ready(command) = &mut state.status {
            *command = [0.0; 3];
            WIND.set(state);
        }
        return Ok(());
    }

    if !matches!(state.status, Status::Ready(_)) {
        println!(
            "TESTPILOT: wind rejected N/E/D (m/s)={wind:.3?}, process_atmosphere_points_callback calls={} valid_batches={}",
            state.activity.calls, state.activity.batches
        );
        return Err(SimulatorError::AtmosphereUnavailable);
    }
    state.status = Status::Ready(prepare_wind(wind)?);
    WIND.set(state);
    Ok(())
}

/// Convert north/east/down in m/s to callback order (east/up/north in ft/s).
/// Both validation and publication must reject the same numeric inputs.
pub fn prepare_wind([x, y, z]: [f32; 3]) -> Result<[f32; 3], SimulatorError> {
    let x = component_ft_s(WIND_AXES[0], x)?;
    let y = component_ft_s(WIND_AXES[1], y)?;
    let z = component_ft_s(WIND_AXES[2], z)?;
    Ok([y, -z, x])
}

/// A finite command in m/s can still overflow when converted to ft/s.
fn component_ft_s(variable: &str, value: f32) -> Result<f32, SimulatorError> {
    const METRES_PER_FOOT: f32 = 0.3048;
    let value_ft_s = value / METRES_PER_FOOT;
    if !value_ft_s.is_finite() {
        return Err(SimulatorError::WindOutOfRange {
            variable: variable.to_owned(),
            value,
        });
    }
    Ok(value_ft_s)
}

/// Process one MSFS batch without allocation, logging or simulator calls.
///
/// # Safety
/// For each accepted range MSFS must supply a live, contiguous allocation for
/// the duration of the call. Input bytes must be initialised and output memory
/// exclusively writable. No pointer is retained.
#[unsafe(no_mangle)]
unsafe extern "C" fn process_atmosphere_points_callback(
    count: i32,
    records: *const u8,
    stride: i32,
    wind: *mut f32,
    density: *mut f32,
) {
    let mut state = WIND.get();
    // SAFETY: MSFS supplies live allocations as described above.
    unsafe { process_buffers(&mut state, count, records, stride, wind, density) };
    WIND.set(state);
}

// MSFS callback buffers

/// MSFS 2020 SDK 0.24.6 `MSFS_Weather.h`: packed `FsAtmospherePoint` size.
const MSFS2020_RECORD_STRIDE: usize = 308;

/// Observed in MSFS 2024 1.9.37.0. A captured record and independent ambient
/// SimVar readings verified the existing density, temperature and pressure
/// offsets (92, 96, 108). The extra bytes are opaque; do not infer other fields.
const MSFS2024_RECORD_STRIDE: usize = 320;

/// Byte offset within each record of the potentially unaligned `f32` air
/// density, in slugs per cubic foot, shared by the two verified layouts.
/// Point `i` starts at `i * stride`; using 308 for a 320-byte batch would
/// read the wrong field in every point after the first.
const DENSITY_OFFSET: usize = 92;

/// A validated nonempty input span, containing a whole number of records.
/// Byte slices allow unaligned input; the stride must be one of the verified sizes.
#[derive(Clone, Copy)]
struct Records<'a> {
    /// All record bytes for this batch; no input memory is modified.
    bytes: &'a [u8],
    /// Distance between consecutive record starts, in bytes.
    stride: usize,
}

/// Check the outputs first. If they are safe, pass even an input error to
/// [`State::fill_batch`] so it can initialise every output slot.
///
/// # Safety
/// MSFS must keep each accepted range in a live contiguous allocation for
/// this call. Input bytes must be initialised and outputs exclusively writable.
unsafe fn process_buffers(
    state: &mut State,
    count: i32,
    records: *const u8,
    stride: i32,
    wind: *mut f32,
    density: *mut f32,
) {
    state.activity.calls += 1;
    let count = match validate_outputs(count, records.addr(), stride, wind.addr(), density.addr()) {
        Ok(0) => return,
        Ok(count) => count,
        Err(error) => return state.fail(error),
    };
    let input = validate_input(count, records.addr(), stride);
    state.fill_batch(Batch {
        // SAFETY: only borrow initialised records after checking their layout and span.
        records: input.map(|length| Records {
            bytes: unsafe { slice::from_raw_parts(records, length) },
            stride: stride as usize,
        }),
        // SAFETY: both output spans are aligned, writable and disjoint from
        // each other and the input. All borrows end before returning to MSFS.
        winds: unsafe { slice::from_raw_parts_mut(wind.cast(), count) },
        densities: unsafe { slice::from_raw_parts_mut(density.cast(), count) },
    });
}

/// All three slices cover the same nonempty batch. MSFS provides space for
/// the outputs and may leave it uninitialised. `MaybeUninit` lets us write
/// each slot without assuming it already contains a value.
struct Batch<'a> {
    /// Keep an input error so the caller can still initialise both outputs.
    records: Result<Records<'a>, CallbackError>,
    /// One east/up/north vector per point.
    winds: &'a mut [MaybeUninit<[f32; 3]>],
    /// One air density per point.
    densities: &'a mut [MaybeUninit<f32>],
}

impl Batch<'_> {
    /// Copy each density once and return the first only if every point was valid.
    fn copy_densities(&mut self) -> Result<f32, CallbackError> {
        let records = self.records?;
        let points = records
            .bytes
            .chunks_exact(records.stride)
            .zip(self.densities.iter_mut());
        let mut first = EMERGENCY_DENSITY;
        for (point, (record, output)) in points.enumerate() {
            // Copy the four bytes directly because the record may be unaligned.
            let value = f32::from_ne_bytes(std::array::from_fn(|i| record[DENSITY_OFFSET + i]));
            if !value.is_finite() || value <= 0.0 {
                return Err(CallbackError::Density { point, value });
            }
            if point == 0 {
                first = value;
            }
            output.write(value);
        }
        Ok(first)
    }

    /// Replace any partial copy with the same fallback density at every point.
    fn fill_density(&mut self, density: f32) {
        self.densities.fill(MaybeUninit::new(density));
    }

    /// Apply one wind vector to every point.
    fn fill_wind(&mut self, wind: [f32; 3]) {
        self.winds.fill(MaybeUninit::new(wind));
    }
}

/// Check the count and buffer addresses supplied by MSFS before creating
/// Rust slices. If either output is unsafe, leave both outputs untouched.
fn validate_outputs(
    count: i32,
    records: usize,
    stride: i32,
    wind: usize,
    density: usize,
) -> Result<usize, CallbackError> {
    // A negative count cannot describe a slice. An empty batch needs no
    // memory access, so MSFS can pass null pointers for all three buffers.
    let count = usize::try_from(count).map_err(|_| CallbackError::NegativeCount(count))?;
    if count == 0 {
        return Ok(0);
    }
    // Each point needs three f32 wind components (12 bytes) and one f32
    // density (4 bytes). Convert the two starting addresses to byte ranges.
    let wind = checked_byte_range::<[f32; 3]>(wind, count, "wind")?;
    let density = checked_byte_range::<f32>(density, count, "density")?;
    ensure_no_overlap(&wind, &density, "wind/density")?;

    // A null input has no bytes to protect. validate_input will reject it,
    // but we can still write calm wind and fallback density to safe outputs.
    if records != 0 {
        // Even fallback writes must leave the input intact. Use the larger
        // of the known and supplied strides to cover both possible layouts.
        // On overflow, saturate at the highest address so the range cannot
        // wrap around and hide an overlap.
        let extent = count.saturating_mul(stride.max(MSFS2020_RECORD_STRIDE as i32) as usize);
        let input = records..records.saturating_add(extent);
        ensure_no_overlap(&input, &wind, "input/wind")?;
        ensure_no_overlap(&input, &density, "input/density")?;
    }
    Ok(count)
}

/// Validate the entire input span using only known layouts, returning its byte length.
/// A different stride could move density, so reject it before reading any records.
fn validate_input(count: usize, records: usize, stride: i32) -> Result<usize, CallbackError> {
    let range = match usize::try_from(stride) {
        Ok(MSFS2020_RECORD_STRIDE) => {
            checked_byte_range::<[u8; MSFS2020_RECORD_STRIDE]>(records, count, "input")?
        }
        Ok(MSFS2024_RECORD_STRIDE) => {
            checked_byte_range::<[u8; MSFS2024_RECORD_STRIDE]>(records, count, "input")?
        }
        _ => return Err(CallbackError::Stride(stride)),
    };
    Ok(range.len())
}

/// Compute the byte range for `count` elements of `T` without dereferencing
/// the pointer. MSFS must still supply a live allocation covering the range.
///
/// For two points, wind needs 2 × 12 bytes and density needs 2 × 4 bytes.
/// The end of each range is the first byte *after* the buffer.
///
/// ```rust,ignore
/// let wind = checked_byte_range::<[f32; 3]>(2000, 2, "wind")?;
/// let density = checked_byte_range::<f32>(2024, 2, "density")?;
/// assert_eq!(wind, 2000..2024);    // Last wind byte is 2023.
/// assert_eq!(density, 2024..2032); // First density byte is 2024.
/// ```
fn checked_byte_range<T>(
    address: usize,
    count: usize,
    buffer: &'static str,
) -> Result<Range<usize>, CallbackError> {
    // Reject overflow in both the byte count and the end address. Either
    // could otherwise wrap around and make an oversized buffer appear to fit.
    let length = count
        .checked_mul(size_of::<T>())
        .ok_or(CallbackError::Storage {
            buffer: "callback",
            reason: "length multiplication overflow",
        })?;
    let invalid = |reason| CallbackError::Storage { buffer, reason };
    // Rust slices require a non-null pointer aligned for T, and every
    // byte in the slice must be reachable with a signed pointer offset.
    if address == 0 || !address.is_multiple_of(align_of::<T>()) {
        return Err(invalid("null or misaligned pointer"));
    }
    if length > isize::MAX as usize {
        return Err(invalid("length exceeds pointer-offset range"));
    }
    let end = address
        .checked_add(length)
        .ok_or_else(|| invalid("address overflow"))?;
    // The entire range must fit in the current WASM linear memory.
    // memory_size counts 64 KiB pages. Compute the byte limit in u64
    // because a full 4 GiB memory exceeds the largest wasm32 usize.
    #[cfg(target_arch = "wasm32")]
    if end as u64 > (std::arch::wasm32::memory_size::<0>() as u64) * 65_536 {
        return Err(invalid("outside linear memory"));
    }
    Ok(address..end)
}

/// Reject buffers that share any bytes. Rust requires exclusive access to
/// each mutable slice, and writing one output must leave the other intact.
///
/// With the two wind vectors from [`checked_byte_range`], density can start at byte 2024.
/// Starting four bytes earlier would overwrite the last wind component.
///
/// ```rust,ignore
/// let wind = 2000..2024;
/// assert!(ensure_no_overlap(&wind, &(2024..2032), "wind/density").is_ok());
/// assert!(ensure_no_overlap(&wind, &(2020..2028), "wind/density").is_err());
/// ```
fn ensure_no_overlap(
    left: &Range<usize>,
    right: &Range<usize>,
    buffer: &'static str,
) -> Result<(), CallbackError> {
    // Two nonempty ranges overlap exactly when each starts before the other ends.
    if left.start < right.end && right.start < left.end {
        return Err(CallbackError::Storage {
            buffer,
            reason: "overlapping buffers",
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ptr::{null, null_mut};

    fn records(densities: &[f32]) -> Vec<u8> {
        records_with_stride(densities, MSFS2020_RECORD_STRIDE)
    }

    fn records_with_stride(densities: &[f32], stride: usize) -> Vec<u8> {
        let mut bytes = vec![0xa5; densities.len() * stride];
        for (record, density) in bytes.chunks_exact_mut(stride).zip(densities) {
            record[92..96].copy_from_slice(&density.to_ne_bytes());
            for (offset, value) in [
                (196, 1.25_f32),
                (200, -2.5),
                (204, 3.75),
                (208, 4.0),
                (212, 5.0),
                (216, 6.0),
            ] {
                record[offset..offset + 4].copy_from_slice(&value.to_ne_bytes());
            }
        }
        bytes
    }

    fn apply(state: &mut State, input: &[u8], stride: i32) -> (Vec<[f32; 3]>, Vec<f32>) {
        let count = input.len() / MSFS2020_RECORD_STRIDE;
        apply_counted(state, input, count, stride)
    }

    fn apply_counted(
        state: &mut State,
        input: &[u8],
        count: usize,
        stride: i32,
    ) -> (Vec<[f32; 3]>, Vec<f32>) {
        let mut winds = vec![[f32::NAN; 3]; count];
        let mut densities = vec![f32::NAN; count];
        // SAFETY: count covers full records only, with independent outputs.
        unsafe {
            process_buffers(
                state,
                count as i32,
                input.as_ptr(),
                stride,
                winds.as_mut_ptr().cast(),
                densities.as_mut_ptr(),
            );
        }
        (winds, densities)
    }

    mod commands {
        use super::*;

        fn reset_for_test() {
            WIND.set(State::default());
        }

        fn callback() -> [f32; 3] {
            let input = records(&[0.0017]);
            let mut wind = [f32::NAN; 3];
            let mut density = f32::NAN;
            // SAFETY: one full record and disjoint writable outputs.
            unsafe {
                process_atmosphere_points_callback(
                    1,
                    input.as_ptr(),
                    MSFS2020_RECORD_STRIDE as i32,
                    wind.as_mut_ptr(),
                    &mut density,
                );
            }
            assert_eq!(density, 0.0017);
            wind
        }

        fn fault_callback() {
            // SAFETY: negative counts are rejected before any pointer is accessed.
            unsafe {
                process_atmosphere_points_callback(-1, null(), 308, null_mut(), null_mut());
            }
        }

        #[test]
        fn diagnostics_track_completed_batches_separately_from_commands_and_faults() {
            reset_for_test();
            let diagnostics = Diagnostics::default();
            diagnostics.report(Duration::ZERO);
            callback();
            diagnostics.report(Duration::ZERO);
            assert_eq!(diagnostics.last.get().unwrap().batches, 1);
            write_wind([2.0, 3.0, 4.0]).unwrap();
            assert_eq!(WIND.get().activity.output, [0.0; 3]);
            diagnostics.report(Duration::ZERO);
            assert!(diagnostics.last.get().unwrap().active);
            let output = callback();
            diagnostics.report(Duration::from_millis(999));
            assert_eq!(diagnostics.last.get().unwrap().batches, 1);
            diagnostics.report(Duration::from_secs(1));
            assert_eq!(diagnostics.last.get().unwrap().batches, 2);
            fault_callback();
            assert_eq!(callback(), [0.0; 3]);
            let activity = WIND.get().activity;
            assert_eq!(activity.calls, 4);
            assert_eq!(activity.batches, 2);
            assert_eq!(activity.output, output);
        }

        #[test]
        fn preparation_checks_every_axis_without_publishing_or_requiring_a_callback() {
            reset_for_test();
            assert_eq!(
                prepare_wind([10.0, -2.5, -5.0]).unwrap(),
                [-8.2021, 16.4042, 32.8084]
            );
            assert_eq!(callback(), [0.0; 3]);
            write_wind([2., 3., 4.]).unwrap();
            let previous = callback();
            for (axis, &name) in WIND_AXES.iter().enumerate() {
                for value in [2e38, -2e38] {
                    let mut command = [0.0; 3];
                    command[axis] = value;
                    assert_eq!(
                        prepare_wind(command),
                        Err(SimulatorError::WindOutOfRange {
                            variable: name.to_owned(),
                            value,
                        })
                    );
                    assert_eq!(callback(), previous);
                }
            }
        }

        #[test]
        fn write_converts_and_replaces_complete_vectors_without_partial_updates() {
            reset_for_test();
            assert!(matches!(
                write_wind([1.0, 2.0, 3.0]),
                Err(SimulatorError::AtmosphereUnavailable)
            ));
            write_wind([0.0; 3]).unwrap();
            assert!(write_wind([1.0; 3]).is_err());
            assert_eq!(callback(), [0.0; 3]);
            write_wind([10.0, -2.5, -5.0]).unwrap();
            let previous = callback();
            assert_eq!(previous, [-8.2021, 16.4042, 32.8084]);
            for axis in 0..3 {
                for invalid in [
                    f32::NAN,
                    f32::INFINITY,
                    f32::NEG_INFINITY,
                    f32::MAX,
                    -f32::MAX,
                ] {
                    let mut values = [1.0, 2.0, 3.0];
                    values[axis] = invalid;
                    assert!(matches!(
                        write_wind(values),
                        Err(SimulatorError::WindOutOfRange { .. })
                    ));
                    assert_eq!(callback(), previous);
                }
            }
            write_wind([0.0, 0.0, 4.0]).unwrap();
            assert_eq!(callback(), [0.0, -13.12336, 0.0]);
            write_wind([0.0, 0.0, 0.0]).unwrap();
            assert_eq!(callback(), [0.0; 3]);
        }

        #[test]
        fn write_rejects_latched_faults_and_cleanup_cannot_clear_them() {
            reset_for_test();
            callback();
            write_wind([10.0, 0.0, 0.0]).unwrap();
            fault_callback();
            write_wind([0.0; 3]).unwrap();
            write_wind([0.0; 3]).unwrap();
            assert_eq!(callback(), [0.0; 3]);
            assert_eq!(
                write_wind([0.0, 0.0, 1.0]),
                Err(SimulatorError::AtmosphereUnavailable)
            );
            assert_eq!(atmosphere_fault(), Some(CallbackError::NegativeCount(-1)));
        }

        #[test]
        fn the_first_fault_survives_checks_cleanup_and_subsequent_callbacks() {
            reset_for_test();
            assert_eq!(atmosphere_fault(), None);
            fault_callback();
            for _ in 0..2 {
                assert_eq!(atmosphere_fault(), Some(CallbackError::NegativeCount(-1)));
                write_wind([0.0; 3]).unwrap();
                assert_eq!(callback(), [0.0; 3]);
                assert_eq!(
                    write_wind([1.0; 3]),
                    Err(SimulatorError::AtmosphereUnavailable)
                );
            }
        }
    }

    mod batches {
        use super::*;

        #[test]
        fn extended_records_preserve_density_and_latch_failures_for_the_whole_batch() {
            let mut state = State::default();
            let input = records_with_stride(&[0.002, 0.0015, 0.001], 320);
            assert_eq!(
                apply_counted(&mut state, &input, 3, 320),
                (vec![[0.0; 3]; 3], vec![0.002, 0.0015, 0.001])
            );
            assert_eq!(state.status, Status::Ready([0.0; 3]));
            assert_eq!(state.activity.stride, 320);
            assert_eq!(state.activity.points, 3);

            state.status = Status::Ready([8.0, -4.0, 2.0]);
            let bad = records_with_stride(&[0.001, f32::NAN, 0.0012], 320);
            assert_eq!(
                apply_counted(&mut state, &bad, 3, 320),
                (vec![[0.0; 3]; 3], vec![0.002; 3])
            );
            assert!(
                matches!(state.fault(), Some(CallbackError::Density { point: 1, value }) if value.is_nan())
            );
            assert_eq!(
                apply_counted(&mut state, &input, 3, 320),
                (vec![[0.0; 3]; 3], vec![0.002, 0.0015, 0.001])
            );
            assert!(
                matches!(state.fault(), Some(CallbackError::Density { point: 1, value }) if value.is_nan())
            );
            assert_eq!(state.activity.batches, 1);
        }

        #[test]
        fn two_points_share_the_wind_and_only_a_complete_batch_updates_the_cache() {
            let mut state = State {
                status: Status::Ready([8.0, -4.0, 2.0]),
                ..State::default()
            };
            let (winds, densities) = apply(&mut state, &records(&[0.002, 0.001]), 308);
            assert_eq!(winds, [[8.0, -4.0, 2.0]; 2]);
            assert_eq!(densities, [0.002, 0.001]);

            // The second point invalidates the whole batch, including the first copy.
            let (winds, densities) = apply(&mut state, &records(&[0.0015, f32::NAN]), 308);
            assert_eq!(winds, [[0.0; 3]; 2]);
            assert_eq!(densities, [0.002, 0.002]);
        }

        #[test]
        fn replay_is_calm_on_load_stop_and_after_latched_faults_preserving_valid_density() {
            let mut state = State::default();
            let input = records(&[0.002, 0.001]);
            assert_eq!(
                apply(&mut state, &input, 308),
                (vec![[0.0; 3]; 2], vec![0.002, 0.001])
            );
            state.status = Status::Ready([8.0, -4.0, 2.0]);
            assert_eq!(apply(&mut state, &input, 308).0, [[8.0, -4.0, 2.0]; 2]);
            state.status = Status::Ready([0.0; 3]);
            assert_eq!(apply(&mut state, &input, 308).0, vec![[0.0; 3]; 2]);
            state.status = Status::Ready([10.0; 3]);
            assert_eq!(apply(&mut state, &input, 307).0, vec![[0.0; 3]; 2]);
            // A valid invocation after an error must never restore upstream wind.
            assert_eq!(
                apply(&mut state, &input, 308),
                (vec![[0.0; 3]; 2], vec![0.002, 0.001])
            );
            assert_eq!(state.fault(), Some(CallbackError::Stride(307)));
        }

        #[test]
        fn bad_later_record_emergency_fills_the_entire_batch_and_latches_failure() {
            let mut state = State::default();
            apply(&mut state, &records(&[0.0017]), 308);
            state.status = Status::Ready([20.0, 0.0, 0.0]);
            let (winds, densities) = apply(&mut state, &records(&[0.002, f32::NAN]), 308);
            assert_eq!(winds, [[0.0; 3]; 2]);
            assert_eq!(densities, [0.0017; 2]);
            assert!(matches!(
                state.fault(),
                Some(CallbackError::Density { point: 1, .. })
            ));
            let input = records(&[0.002]);
            apply(&mut state, &input, 309);
            let (winds, _) = apply(&mut state, &input, 308);
            assert_eq!(winds, [[0.0; 3]]);
            assert!(matches!(
                state.fault(),
                Some(CallbackError::Density { point: 1, value }) if value.is_nan()
            ));
        }
    }

    mod buffers {
        use super::*;

        #[test]
        fn writes_every_point_preserves_density_bits_and_does_not_touch_guards_or_input() {
            for stride in [308, 320] {
                let input = records_with_stride(&[0.002, 0.001_234_567, 0.0024], stride);
                let mut shifted = vec![0xff];
                shifted.extend_from_slice(&input);
                let mut winds = [999.0; 11];
                let mut densities = [999.0; 5];
                let mut state = State {
                    status: Status::Ready([-8.5, 0.0, 16.25]),
                    ..State::default()
                };
                // SAFETY: the shifted input and guarded outputs each fit three points.
                unsafe {
                    process_buffers(
                        &mut state,
                        3,
                        shifted.as_ptr().add(1),
                        stride as i32,
                        winds.as_mut_ptr().add(1),
                        densities.as_mut_ptr().add(1),
                    );
                }
                assert_eq!(&winds[1..10], &[-8.5, 0.0, 16.25].repeat(3));
                for (actual, expected) in
                    densities[1..4]
                        .iter()
                        .zip([0.002_f32, 0.001_234_567, 0.0024])
                {
                    assert_eq!(actual.to_bits(), expected.to_bits());
                }
                assert_eq!(
                    [winds[0], winds[10], densities[0], densities[4]],
                    [999.0; 4]
                );
                assert_eq!(&shifted[1..], input);
                assert_eq!(state.status, Status::Ready([-8.5, 0.0, 16.25]));
                assert_eq!(state.activity.stride, stride);
            }
        }

        #[test]
        fn rejects_unknown_layouts_and_invalid_values_without_clamping() {
            for stride in [-1, 0, 307, 309, 319, 321] {
                let mut state = State::default();
                let (winds, densities) = apply(&mut state, &records(&[0.002]), stride);
                assert_eq!(winds, [[0.0; 3]]);
                assert_eq!(densities, [EMERGENCY_DENSITY]);
                assert_eq!(state.fault(), Some(CallbackError::Stride(stride)));
            }
            for density in [0.0, -0.001, f32::INFINITY, f32::NEG_INFINITY, f32::NAN] {
                let mut state = State::default();
                apply(&mut state, &records(&[density]), 308);
                assert!(matches!(state.fault(), Some(CallbackError::Density { .. })));
            }
            for offset in [196, 200, 204, 208, 212, 216] {
                let mut input = records(&[0.002]);
                input[offset..offset + 4].copy_from_slice(&f32::INFINITY.to_ne_bytes());
                let mut state = State::default();
                let (winds, _) = apply(&mut state, &input, 308);
                assert_eq!(winds, [[0.0; 3]]);
                // Replaced native wind is not used; only input density is copied.
                assert!(state.fault().is_none());
            }
        }

        #[test]
        fn zero_count_dereferences_nothing_and_negative_count_is_rejected() {
            let mut state = State::default();
            // SAFETY: nonpositive counts never access any buffer.
            unsafe {
                process_buffers(&mut state, 0, null(), -1, null_mut(), null_mut());
                assert_eq!(state.status, Status::Waiting);
                process_buffers(&mut state, -1, null(), 308, null_mut(), null_mut());
            }
            assert_eq!(state.fault(), Some(CallbackError::NegativeCount(-1)));
        }

        #[test]
        fn invalid_outputs_are_not_written_and_null_input_receives_emergency_fill() {
            let input = records(&[0.002]);
            let mut output = [77.0_f32; 8];
            let density = output.as_mut_ptr();
            // A null, misaligned or overlapping wind output invalidates both outputs.
            for wind in [null_mut(), density.wrapping_byte_add(1), density] {
                let mut state = State::default();
                // SAFETY: invalid output descriptors are rejected before access.
                unsafe {
                    process_buffers(&mut state, 1, input.as_ptr(), 308, wind, density);
                }
                assert_eq!(output, [77.0; 8]);
                assert!(matches!(state.fault(), Some(CallbackError::Storage { .. })));
            }
            let mut state = State::default();
            // SAFETY: null input is rejected. Both output spans fit and are disjoint.
            unsafe {
                process_buffers(
                    &mut state,
                    1,
                    null(),
                    308,
                    output.as_mut_ptr(),
                    output.as_mut_ptr().add(4),
                );
            }
            assert_eq!(&output[..3], &[0.0; 3]);
            assert_eq!(output[4], EMERGENCY_DENSITY);
            assert_eq!(output[3], 77.0);
            assert!(matches!(
                state.fault(),
                Some(CallbackError::Storage {
                    buffer: "input",
                    ..
                })
            ));
        }

        #[test]
        fn input_overlap_leaves_all_storage_untouched_even_with_an_invalid_stride() {
            // The record occupies floats 4..81. Cover identical starts, partial
            // overlap at either edge and a larger advertised input layout.
            for (wind, density, stride) in [
                (4, 84, 308),
                (2, 84, 308),
                (80, 84, 308),
                (84, 4, 308),
                (84, 80, 308),
                (4, 84, -1),
                (84, 80, 307),
                (84, 81, 312),
                (84, 81, 320),
                (84, 83, 320),
                (81, 84, 320),
            ] {
                let mut storage = [73.0_f32; 88];
                let base = storage.as_mut_ptr();
                let mut state = State::default();
                // SAFETY: the live allocation covers all three ranges. The
                // descriptor must be rejected before creating aliased references.
                unsafe {
                    process_buffers(
                        &mut state,
                        1,
                        base.add(4).cast(),
                        stride,
                        base.add(wind),
                        base.add(density),
                    );
                }
                assert_eq!(storage, [73.0; 88]);
                assert!(matches!(
                    state.fault(),
                    Some(CallbackError::Storage {
                        reason: "overlapping buffers",
                        ..
                    })
                ));
            }
        }

        #[test]
        fn initialises_fresh_outputs_on_success_and_emergency_fill() {
            for stride in [308, 320] {
                for (value, expected) in [(0.0017, 0.0017), (f32::NAN, EMERGENCY_DENSITY)] {
                    let input = records_with_stride(&[value], stride);
                    let mut wind = MaybeUninit::<[f32; 3]>::uninit();
                    let mut density = MaybeUninit::<f32>::uninit();
                    let mut state = State::default();
                    // SAFETY: full record and disjoint writable outputs. Both paths
                    // initialise all output elements before returning.
                    unsafe {
                        process_buffers(
                            &mut state,
                            1,
                            input.as_ptr(),
                            stride as i32,
                            wind.as_mut_ptr().cast(),
                            density.as_mut_ptr(),
                        );
                        assert_eq!(wind.assume_init(), [0.0; 3]);
                        assert_eq!(density.assume_init(), expected);
                    }
                }
            }
        }

        #[test]
        fn length_and_address_checks_reject_overflow_without_accessing_storage() {
            assert!(checked_byte_range::<[f32; 3]>(4, usize::MAX, "test").is_err());
            assert!(checked_byte_range::<[f32; 3]>(usize::MAX - 3, 1, "test").is_err());
            assert!(checked_byte_range::<u8>(4, isize::MAX as usize + 1, "test").is_err());
        }

        #[test]
        fn two_wind_vectors_can_touch_but_must_not_overlap_the_density_buffer() {
            let wind = checked_byte_range::<[f32; 3]>(2000, 2, "wind").unwrap();
            let density = checked_byte_range::<f32>(2024, 2, "density").unwrap();
            assert_eq!(wind, 2000..2024);
            assert_eq!(density, 2024..2032);
            assert!(ensure_no_overlap(&wind, &density, "wind/density").is_ok());

            let density = checked_byte_range::<f32>(2020, 2, "density").unwrap();
            assert!(ensure_no_overlap(&wind, &density, "wind/density").is_err());
        }
    }
}
