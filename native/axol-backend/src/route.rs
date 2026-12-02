use std::slice;

// Samples come from the controller's seeded generator so both implementations
// explore identical configurations. Each tree edge needs independent clearance.
fn search(
    start: &[f64],
    goal: &[f64],
    max_nodes: usize,
    extension: f64,
    mut sample: impl FnMut(&mut [f64]) -> bool,
    mut edge: impl FnMut(&[f64], &[f64]) -> i32,
) -> Result<Vec<Vec<f64>>, i32> {
    let allowed = |code| match code {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(-1),
    };
    if allowed(edge(start, goal))? {
        return Ok(vec![start.to_vec(), goal.to_vec()]);
    }
    let mut nodes = vec![(start.to_vec(), 0usize)];
    let mut target = vec![0.; start.len()];
    let distance = |a: &[f64], b: &[f64]| {
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - y) * (x - y))
            .sum::<f64>()
            .sqrt()
    };
    for _ in 0..max_nodes {
        if nodes.len() >= max_nodes {
            break;
        }
        if !sample(&mut target) {
            return Err(-1);
        }
        let mut best = 0;
        let mut shortest = distance(&nodes[0].0, &target);
        for (i, (point, _)) in nodes.iter().enumerate().skip(1) {
            let d = distance(point, &target);
            if d < shortest {
                shortest = d;
                best = i;
            }
        }
        let parent = &nodes[best].0;
        let ratio = (extension / shortest.max(1e-15)).min(1.);
        let next: Vec<_> = parent
            .iter()
            .zip(&target)
            .map(|(p, t)| p + (t - p) * ratio)
            .collect();
        if !allowed(edge(parent, &next))? || shortest <= 1e-12 {
            continue;
        }
        let done = allowed(edge(&next, goal))?;
        let mut index = nodes.len();
        nodes.push((next, best));
        if done {
            let mut path = vec![goal.to_vec()];
            loop {
                path.push(nodes[index].0.clone());
                if index == 0 {
                    break;
                }
                index = nodes[index].1;
            }
            path.reverse();
            return Ok(path);
        }
    }
    Err(0)
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_route(
    start: *const f64,
    goal: *const f64,
    dof: usize,
    max_nodes: usize,
    extension: f64,
    sample: extern "C" fn(*mut f64) -> i32,
    edge: extern "C" fn(*const f64, *const f64) -> i32,
    output: *mut f64,
) -> i32 {
    if start.is_null()
        || goal.is_null()
        || output.is_null()
        || dof == 0
        || max_nodes < 2
        || !extension.is_finite()
        || extension <= 0.
    {
        return -1;
    }
    let a = unsafe { slice::from_raw_parts(start, dof) };
    let b = unsafe { slice::from_raw_parts(goal, dof) };
    match search(
        a,
        b,
        max_nodes,
        extension,
        |q| sample(q.as_mut_ptr()) == 1,
        |x, y| edge(x.as_ptr(), y.as_ptr()),
    ) {
        Ok(path) => {
            let len = path.len();
            let out = unsafe { slice::from_raw_parts_mut(output, len * dof) };
            for (row, point) in out.chunks_exact_mut(dof).zip(path) {
                row.copy_from_slice(&point);
            }
            len as i32
        }
        Err(code) => code,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn detour_checks_mid_edge_with_clear_endpoints() {
        let clear = |a: &[f64], b: &[f64]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let t = (-(a[0] * d[0] + a[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
            ((a[0] + t * d[0]).hypot(a[1] + t * d[1]) > 0.25) as i32
        };
        let path = search(
            &[-1., 0.],
            &[1., 0.],
            4,
            3.,
            |q| {
                q.copy_from_slice(&[0., 1.]);
                true
            },
            clear,
        )
        .unwrap();
        assert_eq!(path, vec![vec![-1., 0.], vec![0., 1.], vec![1., 0.]]);
        assert!(path.windows(2).all(|w| clear(&w[0], &w[1]) == 1));
        assert_eq!(
            search(&[-1., 0.], &[1., 0.], 4, 3., |_| false, clear),
            Err(-1)
        );
    }
}
