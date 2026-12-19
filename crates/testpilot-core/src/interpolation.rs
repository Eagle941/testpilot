use std::time::Duration;

use testpilot_config::Sample;

/// Subtract timestamps at Duration precision before reducing the fraction to f32.
pub fn interpolate(start: Sample, end: Sample, time: Duration) -> f32 {
    let elapsed = (time - start.time).as_secs_f64();
    let duration = (end.time - start.time).as_secs_f64();
    lerp(start.value, end.value, (elapsed / duration) as f32)
}

/// Convert a validated source sample to simulator units. Only the source
/// interval is required to have a finite width.
pub fn convert(value: f32, source: [f32; 2], target: [f32; 2]) -> Option<f32> {
    let converted = if source == target {
        value
    } else {
        let [low, high] = source;
        let fraction = (value - low) / (high - low);
        lerp(target[0], target[1], fraction)
    };
    converted.is_finite().then_some(converted)
}

/// Interpolate a fraction in [0, 1] without leaving the interval by rounding.
/// Opposite signs can overflow the difference. For equal signs, working from
/// the nearer endpoint avoids cancellation and preserves constant segments.
fn lerp(start: f32, end: f32, fraction: f32) -> f32 {
    if fraction == 0.0 {
        return start;
    }
    if fraction == 1.0 {
        return end;
    }
    if fraction == 0.5 {
        // At the tie, subtracting from either endpoint can round twice.
        return start.midpoint(end);
    }
    if start.is_sign_negative() != end.is_sign_negative() {
        (1.0 - fraction) * start + fraction * end
    } else if fraction < 0.5 {
        start + fraction * (end - start)
    } else {
        end + (1.0 - fraction) * (start - end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolation_uses_the_actual_time_gap_and_preserves_endpoints() {
        let a = Sample {
            time: Duration::from_millis(350),
            value: -20.0,
        };
        let b = Sample {
            time: Duration::from_millis(1150),
            value: 60.0,
        };
        assert_eq!(interpolate(a, b, a.time), a.value);
        assert_eq!(interpolate(a, b, Duration::from_millis(550)), 0.0);
        assert_eq!(interpolate(a, b, Duration::from_millis(950)), 40.0);
        assert_eq!(interpolate(a, b, b.time), b.value);
    }

    #[test]
    fn conversion_maps_endpoints_and_rejects_non_finite_results() {
        let source = [-25., 25.];
        let target = [-16383., 16384.];
        assert_eq!(convert(-25., source, target), Some(-16383.));
        assert_eq!(convert(0., source, target), Some(0.5));
        assert_eq!(convert(25., source, target), Some(16384.));
        for range in [target, source] {
            for value in [f32::NEG_INFINITY, f32::INFINITY, f32::NAN] {
                assert_eq!(convert(value, source, range), None);
            }
        }
        assert_eq!(convert(0., source, [-f32::MAX, f32::MAX]), Some(0.0));
        // The fraction rounds to 1.0 just before the upper endpoint.
        assert_eq!(convert(-1e-20, [-1., 0.], [-1., 0.1]), Some(0.1));
    }

    #[test]
    fn interpolation_then_conversion_stays_in_bounds_for_adjacent_source_values() {
        for high in [0.1_f32, -0.1, 25., f32::MAX] {
            let low = high.next_down();
            let source = [low, high];
            for (first, last) in [(low, low), (high, high), (low, high), (high, low)] {
                let a = Sample {
                    time: Duration::ZERO,
                    value: first,
                };
                let b = Sample {
                    time: Duration::from_secs(1),
                    value: last,
                };
                for millis in 0..=1000 {
                    let value = interpolate(a, b, Duration::from_millis(millis));
                    if first == last {
                        assert_eq!(value, first);
                    }
                    let mapped = convert(value, source, [-1., 1.]).unwrap();
                    assert!(
                        mapped == -1.0 || mapped == 1.0,
                        "{value} mapped to {mapped}"
                    );
                }
            }
        }
    }

    #[test]
    fn finite_extreme_ranges_keep_their_endpoints_and_midpoint() {
        let half_max = f32::MAX / 2.;
        let source = [-half_max, half_max];
        for (value, expected) in [(-half_max, 0.), (0., 0.5), (half_max, 1.)] {
            assert_eq!(convert(value, source, [0., 1.]), Some(expected));
        }
        assert_eq!(convert(1., source, source), Some(1.));
        let smallest = 0.0_f32.next_up();
        assert_eq!(convert(smallest, [0., 2. * smallest], [0., 1.]), Some(0.5));
        for (from, to) in [(1e20, 1e25), (1e-20, 1e-25)] {
            assert_eq!(convert(from / 2., [0., from], [0., to]), Some(to / 2.));
        }
    }

    #[test]
    fn extreme_samples_interpolate_in_both_directions_across_a_short_gap() {
        // At this offset, absolute f64 seconds cannot distinguish adjacent nanoseconds.
        let time = Duration::from_secs(1 << 30);
        for value in [f32::MAX, -f32::MAX] {
            let a = Sample { time, value };
            let b = Sample {
                time: time + Duration::from_nanos(4),
                value: -value,
            };
            let quarter = interpolate(a, b, time + Duration::from_nanos(1));
            assert!(quarter.is_finite() && quarter.signum() == value.signum());
            assert_eq!(interpolate(a, b, time + Duration::from_nanos(2)), 0.);
            assert_eq!(interpolate(a, b, b.time), -value);
        }
    }
}
