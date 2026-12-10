use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::slice;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Frame {
    x: f64,
    y: f64,
    z: f64,
    w: f64,
    i: f64,
    j: f64,
    k: f64,
}
impl Frame {
    pub(crate) fn orientation(self) -> UnitQuaternion<f64> {
        UnitQuaternion::new_unchecked(Quaternion::new(self.w, self.i, self.j, self.k))
    }
    pub(crate) fn position(self) -> Vector3<f64> {
        Vector3::new(self.x, self.y, self.z)
    }
}
#[repr(C)]
pub struct Joint {
    parent: i32,
    slot: i32,
    origin: Frame,
    ax: f64,
    ay: f64,
    az: f64,
}
/// Emit root and all child frames in the validated parent-first model order.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn axol_frames(
    joints: *const Joint,
    n: usize,
    angles: *const f64,
    dof: usize,
    output: *mut Frame,
) -> i32 {
    if joints.is_null() || angles.is_null() || output.is_null() {
        return -1;
    }
    let joints = unsafe { slice::from_raw_parts(joints, n) };
    let angles = unsafe { slice::from_raw_parts(angles, dof) };
    let frames = unsafe { slice::from_raw_parts_mut(output, n + 1) };
    if angles.iter().any(|x| !x.is_finite()) {
        return -1;
    }
    frames[0] = Frame {
        x: 0.,
        y: 0.,
        z: 0.,
        w: 1.,
        i: 0.,
        j: 0.,
        k: 0.,
    };
    for (index, joint) in joints.iter().enumerate() {
        if joint.parent < 0 || joint.parent as usize > index {
            return -1;
        }
        let parent = frames[joint.parent as usize];
        let p = parent.position() + parent.orientation() * joint.origin.position();
        let mut q = parent.orientation() * joint.origin.orientation();
        if joint.slot >= 0 {
            let Some(angle) = angles.get(joint.slot as usize) else {
                return -1;
            };
            let (s, c) = (angle / 2.).sin_cos();
            q *= UnitQuaternion::new_unchecked(Quaternion::new(
                c,
                s * joint.ax,
                s * joint.ay,
                s * joint.az,
            ));
        }
        let r = q.quaternion();
        frames[index + 1] = Frame {
            x: p.x,
            y: p.y,
            z: p.z,
            w: r.w,
            i: r.i,
            j: r.j,
            k: r.k,
        };
    }
    0
}
