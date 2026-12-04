//! Basic geometry tests for polygons and line segments.
//!
//! Matches Python `geo/polygons.py`. A ring is a slice of (x, y) points,
//! open or closed (the closing vertex is ignored).

/// True if the point is inside the polygon (ray casting).
pub fn point_in_polygon(x: f64, y: f64, ring: &[(f64, f64)]) -> bool {
    let n = ring.len();
    let mut inside = false;
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (xi, yi) = ring[i];
        let (xj, yj) = ring[j];
        if (yi > y) != (yj > y) {
            let x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi;
            if x < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// True if the point lies on the polygon boundary (tolerance 1e-6 m).
pub fn point_on_boundary(x: f64, y: f64, ring: &[(f64, f64)]) -> bool {
    let n = ring.len();
    for i in 0..n {
        let (ax, ay) = ring[i];
        let (bx, by) = ring[(i + 1) % n];
        let (dx, dy) = (bx - ax, by - ay);
        let ll = dx * dx + dy * dy;
        if ll <= 0.0 {
            continue;
        }
        let t = ((x - ax) * dx + (y - ay) * dy) / ll;
        if t < -1e-9 || t > 1.0 + 1e-9 {
            continue;
        }
        let (px, py) = (ax + t * dx, ay + t * dy);
        if ((x - px).hypot(y - py)) < 1e-6 {
            return true;
        }
    }
    false
}

/// Shortest distance from the point to the polygon boundary (metres).
pub fn ring_distance(x: f64, y: f64, ring: &[(f64, f64)]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        let (ax, ay) = ring[i];
        let (bx, by) = ring[(i + 1) % n];
        let (dx, dy) = (bx - ax, by - ay);
        let ll = dx * dx + dy * dy;
        let d = if ll <= 0.0 {
            (x - ax).hypot(y - ay)
        } else {
            let t = (((x - ax) * dx + (y - ay) * dy) / ll).clamp(0.0, 1.0);
            (x - ax - t * dx).hypot(y - ay - t * dy)
        };
        if d < best {
            best = d;
        }
    }
    best
}

fn cross(o: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

/// True if two segments cross strictly (shared endpoints do not count).
pub fn proper_cross(p1: (f64, f64), p2: (f64, f64), p3: (f64, f64), p4: (f64, f64)) -> bool {
    let d1 = cross(p3, p4, p1);
    let d2 = cross(p3, p4, p2);
    let d3 = cross(p1, p2, p3);
    let d4 = cross(p1, p2, p4);
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

/// True if the segment lies entirely inside the polygon (boundary included).
pub fn segment_inside(a: (f64, f64), b: (f64, f64), ring: &[(f64, f64)]) -> bool {
    let mx = (a.0 + b.0) / 2.0;
    let my = (a.1 + b.1) / 2.0;
    if !(point_in_polygon(mx, my, ring) || point_on_boundary(mx, my, ring)) {
        return false;
    }
    let n = ring.len();
    for i in 0..n {
        let p = ring[i];
        let q = ring[(i + 1) % n];
        if proper_cross(a, b, p, q) {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    }

    #[test]
    fn inside_outside_and_boundary() {
        let ring = square();
        assert!(point_in_polygon(5.0, 5.0, &ring));
        assert!(!point_in_polygon(15.0, 5.0, &ring));
        assert!(point_on_boundary(0.0, 5.0, &ring));
        assert!(!point_on_boundary(5.0, 5.0, &ring));
    }

    #[test]
    fn ring_distance_and_segments() {
        let ring = square();
        assert!((ring_distance(5.0, -3.0, &ring) - 3.0).abs() < 1e-9);
        assert!(segment_inside((1.0, 1.0), (9.0, 9.0), &ring));
        assert!(!segment_inside((1.0, 1.0), (15.0, 9.0), &ring));
        // A chord along the boundary counts as inside (boundary included).
        assert!(segment_inside((0.0, 0.0), (10.0, 0.0), &ring));
        assert!(proper_cross((-1.0, 5.0), (11.0, 5.0), (5.0, -1.0), (5.0, 11.0)));
    }
}
