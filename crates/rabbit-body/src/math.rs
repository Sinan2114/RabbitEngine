//! Small SI-vector math used by geometry-free dynamics and surface adapters.
pub(crate) type V = [f64; 3];
pub(crate) fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub(crate) fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(crate) fn mul(a: V, b: f64) -> V {
    [a[0] * b, a[1] * b, a[2] * b]
}
pub(crate) fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub(crate) fn norm(x: V) -> f64 {
    dot(x, x).sqrt()
}
pub(crate) fn unit(x: V) -> V {
    let d = norm(x);
    if d > 1e-12 {
        mul(x, 1. / d)
    } else {
        [0., 1., 0.]
    }
}
pub(crate) fn mix(a: V, b: V, t: f64) -> V {
    add(mul(a, 1. - t), mul(b, t))
}
