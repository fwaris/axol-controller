use std::sync::OnceLock;

struct Filter {
    start: usize,
    weights: Vec<f32>,
}

fn cubic(x: f32) -> f32 {
    let x = x.abs();
    if x < 1.0 {
        ((1.5 * x - 2.5) * x) * x + 1.0
    } else if x < 2.0 {
        ((-0.5 * x + 2.5) * x - 4.0) * x + 2.0
    } else {
        0.0
    }
}

fn filters(input: usize, output: usize) -> Vec<Filter> {
    let scale = input as f32 / output as f32;
    let support = 2.0 * scale.max(1.0);
    let inverse = scale.max(1.0).recip();
    (0..output)
        .map(|index| {
            let center = scale * (index as f32 + 0.5);
            let start = (center - support + 0.5) as usize;
            let end = ((center + support + 0.5) as usize).min(input);
            let mut weights: Vec<_> = (start..end)
                .map(|k| cubic((((k as f32 - center) as f64 + 0.5) * inverse as f64) as f32))
                .collect();
            let total: f32 = weights.iter().sum();
            for w in &mut weights {
                *w /= total;
            }
            Filter { start, weights }
        })
        .collect()
}

/// Resample the native 1920 by 1200 mosaic and mirror-pad the policy input.
pub fn prepare_camera(
    input: &[u8],
    bgra: bool,
    output: &mut [u8],
    cancelled: impl Fn() -> bool,
) -> i32 {
    let channels = if bgra { 4 } else { 3 };
    if input.len() != 1920 * 1200 * channels || output.len() != 320 * 192 * 4 {
        return -1;
    }
    static HORIZONTAL: OnceLock<Vec<Filter>> = OnceLock::new();
    static VERTICAL: OnceLock<Vec<Filter>> = OnceLock::new();
    let horizontal = HORIZONTAL.get_or_init(|| filters(1920, 307));
    let vertical = VERTICAL.get_or_init(|| filters(1200, 192));
    let mut temporary = vec![[0f32; 3]; 307 * 1200];
    for (y, row) in input.chunks_exact(1920 * channels).enumerate() {
        if cancelled() {
            return 1;
        }
        for (x, f) in horizontal.iter().enumerate() {
            let sum = &mut temporary[y * 307 + x];
            for (pixel, &weight) in row[f.start * channels..]
                .chunks_exact(channels)
                .zip(&f.weights)
            {
                for c in 0..3 {
                    sum[c] = (pixel[if bgra { 2 - c } else { c }] as f32).mul_add(weight, sum[c]);
                }
            }
        }
    }
    for (y, f) in vertical.iter().enumerate() {
        if cancelled() {
            return 1;
        }
        for x in 0..320 {
            let source = if x < 307 { x } else { 612 - x };
            let mut sum = [0f32; 3];
            for (k, &weight) in f.weights.iter().enumerate() {
                let p = temporary[(f.start + k) * 307 + source];
                for c in 0..3 {
                    sum[c] = p[c].mul_add(weight, sum[c]);
                }
            }
            let pixel = &mut output[(y * 320 + x) * 4..][..4];
            for c in 0..3 {
                pixel[c] = sum[c].clamp(0., 255.).round_ties_even() as u8;
            }
            pixel[3] = 255;
        }
    }
    0
}

/// # Safety
/// The caller must pin disjoint input/output buffers of the indicated lengths
/// and keep the cancellation callback alive until this synchronous call returns.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_prepare_camera(
    input: *const u8,
    input_len: usize,
    bgra: i32,
    output: *mut u8,
    output_len: usize,
    cancelled: extern "C" fn() -> i32,
) -> i32 {
    if input.is_null()
        || output.is_null()
        || !(0..=1).contains(&bgra)
        || input_len != 1920 * 1200 * if bgra == 1 { 4 } else { 3 }
        || output_len != 320 * 192 * 4
    {
        return -1;
    }
    let data = unsafe { std::slice::from_raw_parts(input, input_len) };
    let rgba = unsafe { std::slice::from_raw_parts_mut(output, output_len) };
    prepare_camera(data, bgra == 1, rgba, || cancelled() != 0)
}
mod authority;
mod collision;
mod frames;
mod ik;
mod route;
mod swept;
mod trajectory;
mod tools;
mod wrist;

mod task_admission;

mod checked_task;
pub mod retime;
pub mod solved;
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

mod task_solver;

mod task_scene;
