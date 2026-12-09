//! Polyline helpers: midpoint, interpolation, stitching, length clipping.
//!
//! Matches Python `geo/paths.py`. Points are (x, y) in metres.

/// Length-weighted midpoint of a polyline.
pub fn polyline_midpoint(points: &[(f64, f64)]) -> (f64, f64) {
    if points.is_empty() {
        return (0.0, 0.0);
    }
    if points.len() == 1 {
        return points[0];
    }
    let seg_len: Vec<f64> = points.windows(2).map(|w| dist(w[0], w[1])).collect();
    let half: f64 = seg_len.iter().sum::<f64>() / 2.0;
    let mut acc = 0.0;
    for (i, w) in points.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let length = seg_len[i];
        if length > 0.0 && acc + length >= half {
            let f = (half - acc) / length;
            return (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f);
        }
        acc += length;
    }
    points[points.len() - 1]
}

/// Linear interpolation between two points.
pub fn lerp(p: (f64, f64), q: (f64, f64), t: f64) -> (f64, f64) {
    (p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t)
}

/// Euclidean distance between two points.
pub fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

/// Shortest distance from the point to the polyline (metres). A single-point
/// polyline degenerates to the point distance.
pub fn polyline_distance(x: f64, y: f64, pts: &[(f64, f64)]) -> f64 {
    let mut best = f64::INFINITY;
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let ll = dx * dx + dy * dy;
        let d = if ll <= 0.0 {
            (x - a.0).hypot(y - a.1)
        } else {
            let t = (((x - a.0) * dx + (y - a.1) * dy) / ll).clamp(0.0, 1.0);
            (x - a.0 - t * dx).hypot(y - a.1 - t * dy)
        };
        if d < best {
            best = d;
        }
    }
    if best.is_infinite() {
        if let Some(p) = pts.first() {
            best = (x - p.0).hypot(y - p.1);
        }
    }
    best
}

/// Append `src` to `dst`, dropping a duplicated joint point.
pub fn append_path(dst: &mut Vec<(f64, f64)>, src: &[(f64, f64)]) {
    if src.is_empty() {
        return;
    }
    if dst.last().map(|p| dist(*p, src[0]) < 1e-6).unwrap_or(false) {
        dst.extend_from_slice(&src[1..]);
    } else {
        dst.extend_from_slice(src);
    }
}

/// Prefix of a polyline up to `max_dist` metres.
pub fn truncate_path(points: &[(f64, f64)], max_dist: f64) -> Vec<(f64, f64)> {
    if points.is_empty() {
        return vec![];
    }
    if max_dist <= 1e-9 {
        return vec![points[0]];
    }
    let mut out = vec![points[0]];
    let mut acc = 0.0;
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let seg = dist(a, b);
        if seg <= 1e-12 {
            continue;
        }
        if acc + seg <= max_dist + 1e-9 {
            out.push(b);
            acc += seg;
        } else {
            let f = (max_dist - acc) / seg;
            out.push(lerp(a, b, f));
            return out;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn midpoint_and_truncation() {
        let pts = vec![(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)];
        assert_eq!(polyline_midpoint(&pts), (10.0, 0.0));
        let cut = truncate_path(&pts, 15.0);
        assert_eq!(cut.len(), 3);
        assert!((cut[2].0 - 15.0).abs() < 1e-9);
    }

    #[test]
    fn append_dedupes_the_joint() {
        let mut dst = vec![(0.0, 0.0), (5.0, 0.0)];
        append_path(&mut dst, &[(5.0, 0.0), (9.0, 0.0)]);
        assert_eq!(dst.len(), 3);
        assert_eq!(dst[2], (9.0, 0.0));
    }

    #[test]
    fn polyline_distance_hits_the_segments() {
        let pts = vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)];
        assert!((polyline_distance(5.0, -3.0, &pts) - 3.0).abs() < 1e-9);
        assert!((polyline_distance(13.0, 5.0, &pts) - 3.0).abs() < 1e-9);
        assert!((polyline_distance(5.0, 5.0, &pts) - 5.0).abs() < 1e-9);
        // Degenerate single-point polyline: the point distance.
        assert!((polyline_distance(1.0, 1.0, &[(2.0, 3.0)]) - (1.0f64).hypot(2.0)).abs() < 1e-9);
    }
}
