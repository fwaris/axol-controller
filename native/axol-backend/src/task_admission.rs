//! Admission order for a solved workstation chunk. Solves, model-specific scene
//! preparation and submission deadlines are supplied by the request owner.
const MIN_FRACTION: f64 = 0.015625;

fn choose(
    sequential: bool,
    mut solve: impl FnMut(f64, bool) -> Result<(i32, f64), ()>,
    mut validate: impl FnMut(i32) -> Result<i32, ()>,
) -> Result<(), ()> {
    let mut fraction = 1.;
    let mut repairs = if sequential { 3 } else { 1 };
    let mut repair_model = false;
    let mut rejected = false;
    loop {
        let (mut count, approach) = solve(fraction, repair_model)?;
        if !(0..=32).contains(&count) || !(approach > 0. && approach <= fraction) {
            return Err(());
        }
        repair_model = false;
        if count == 0 {
            if sequential && rejected && fraction > MIN_FRACTION {
                fraction *= 0.5;
                repairs = 0;
                continue;
            }
            return Err(());
        }
        loop {
            match validate(count)? {
                0 => return Ok(()),
                2 if repairs > 0 => {
                    repairs -= 1;
                    repair_model = true;
                    fraction = approach;
                    rejected = true;
                    break;
                }
                1 | 2 => {
                    rejected = true;
                    if count > 1 {
                        count = (count + 1) / 2;
                    } else if sequential && approach > MIN_FRACTION {
                        fraction = approach * 0.5;
                        repairs = 0;
                        break;
                    } else {
                        return Err(());
                    }
                }
                _ => return Err(()),
            }
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn axol_admit_task(
    sequential: i32,
    solve: extern "C" fn(f64, i32, *mut f64) -> i32,
    validate: extern "C" fn(i32) -> i32,
) -> i32 {
    let result = choose(
        sequential != 0,
        |fraction, repair| {
            let mut approach = fraction;
            let rows = solve(fraction, repair as i32, &mut approach);
            if rows < 0 {
                Err(())
            } else {
                Ok((rows, approach))
            }
        },
        |rows| match validate(rows) {
            code @ 0..=2 => Ok(code),
            _ => Err(()),
        },
    );
    if result.is_ok() { 0 } else { 1 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repairs_before_shortening_and_halves_rounded_up() {
        let mut solves = vec![];
        let mut prefixes = vec![];
        choose(
            false,
            |f, r| {
                solves.push((f, r));
                Ok((5, f))
            },
            |n| {
                prefixes.push(n);
                Ok(match prefixes.len() {
                    1 | 2 => 2,
                    3 => 1,
                    _ => 0,
                })
            },
        )
        .unwrap();
        assert_eq!(solves, [(1., false), (1., true)]);
        assert_eq!(prefixes, [5, 5, 3, 2]);
    }

    #[test]
    fn shortens_from_actual_approach_and_stops_at_minimum() {
        let mut fractions = vec![];
        assert!(
            choose(
                true,
                |f, _| {
                    fractions.push(f);
                    Ok((if fractions.len() == 1 { 1 } else { 0 }, f.min(0.125)))
                },
                |_| Ok(1)
            )
            .is_err()
        );
        assert_eq!(fractions, [1., 0.0625, 0.03125, 0.015625]);
    }
}
