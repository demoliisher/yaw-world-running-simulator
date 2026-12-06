//! Stroll path generation for scoring-run playback.
//!
//! Matches Python `routing/stroll.py`. The planned route is treated as a
//! road centerline; the generated path keeps to the right of it, wanders
//! with a bounded heading noise, and is precomputed so playback never
//! stops to search. The running track is the exception: eight standard
//! lanes, one picked per northern-entrance passage.
//!
//! The RNG here is a seeded PCG-like LCG: the Python implementation used
//! Mersenne Twister, so streams differ per seed — the same seed still
//! reproduces the same record within one language.

use crate::geo::polygons::point_in_polygon;

pub const ROAD_WIDTH_M: f64 = 20.0; // every road, globally uniform
pub const HALF_ROAD_WIDTH_M: f64 = ROAD_WIDTH_M / 2.0;
pub const HEADING_MAX_DEG: f64 = 5.0; // fixed bound of the heading noise
pub const RIGHT_PREFERRED_M: f64 = 2.5;
pub const EDGE_MARGIN_M: f64 = 0.25;

pub const REVERSAL_ANGLE_RAD: f64 = 150.0_f64.to_radians(); // a U-turn
pub const CORNER_MIN_ANGLE_RAD: f64 = 25.0_f64.to_radians(); // map jitter floor
pub const SHARP_CORNER_RAD: f64 = 40.0_f64.to_radians(); // always rounded
pub const CORNER_PEAK_RATIO: f64 = 1.6; // a corner stands out from its bends
pub const MIN_TURN_RADIUS_M: f64 = 0.75; // arc radius floor at sharp corners
pub const ANCHOR_ZONE_M: f64 = 4.0;
pub const NOISE_ZONE_M: f64 = 4.0;
pub const END_FADE_M: f64 = 6.0; // lane collapses at start and finish
pub const TANGENT_WINDOW_M: f64 = 0.8;
pub const SAMPLE_M: f64 = 0.5;
pub const SIMPLIFY_M: f64 = 0.08;
pub const CENTER_SIMPLIFY_M: f64 = 0.4; // drop map polyline jitter first
pub const ARC_STEP_M: f64 = 0.4;
pub const NOISE_MAX_M: f64 = 1.6;
pub const PERIOD_SEC: f64 = 5.0; // official app: setInterval(5000L)
pub const STROLL_STEP_M: f64 = 1.75 * PERIOD_SEC; // knot spacing (geometry)
pub const TRACK_TOL_M: f64 = 1.2; // centerline this close is on the track
pub const TRACK_DECISION_TOL_M: f64 = 2.5; // northern-entrance passage
pub const TRACK_LANE_COUNT: i64 = 8; // standard 400 m track: eight lanes
pub const TRACK_LANE_WIDTH_M: f64 = 1.22; // standard lane width
pub const TRACK_LANE_RAMP_M: f64 = 15.0; // lane change after a decision
pub const TRACK_LANE_NOISE: f64 = 0.25; // keep the wander inside one lane

/// A precomputed walk path and the parameters that produced it.
#[derive(Debug, Clone)]
pub struct StrollPath {
    pub points: Vec<(f64, f64)>,
    pub total_m: f64,
    pub step_m: f64,
    pub reversals: usize,
    /// Signed lateral offset (metres, right positive) of every point from
    /// the route centerline.
    pub lat_offsets: Vec<f64>,
}

/// One rounded corner of the route.
#[derive(Debug, Clone)]
struct Corner {
    s_in: f64,
    s_out: f64,
    lane: f64,
    points: Vec<(f64, f64)>,
}

/// A track lane zone: stations with signed lane targets (smoothstep between).
#[derive(Debug, Clone)]
struct TrackZone {
    s0: f64,
    s1: f64,
    controls: Vec<(f64, f64)>,
}

/// Seeded PRNG (64-bit LCG); replaces Python's Mersenne Twister.
#[derive(Debug, Clone)]
pub struct StrollRng(u64);

impl StrollRng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_add(0x9E3779B97F4A7C15))
    }

    pub fn next_f64(&mut self) -> f64 {
        // xorshift64* — decent statistical quality in two lines.
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        let v = x.wrapping_mul(0x2545F4914F6CDD1D);
        (v >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_f64()
    }

    pub fn randrange(&mut self, lo: i64, hi_incl: i64) -> i64 {
        lo + (self.next_f64() * (hi_incl - lo + 1) as f64).floor() as i64
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

fn dedupe(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = vec![];
    for &p in points {
        if out.is_empty() || dist(out[out.len() - 1], p) > 1e-9 {
            out.push(p);
        }
    }
    out
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Station lookup on the route centerline.
#[derive(Debug, Clone)]
pub struct Centerline {
    pub pts: Vec<(f64, f64)>,
    seg_len: Vec<f64>,
    cum: Vec<f64>,
    pub total: f64,
}

impl Centerline {
    pub fn new(points: Vec<(f64, f64)>) -> Self {
        let mut seg_len = vec![];
        let mut cum = vec![0.0];
        for w in points.windows(2) {
            let length = dist(w[0], w[1]);
            seg_len.push(length);
            cum.push(cum[cum.len() - 1] + length);
        }
        let total = cum[cum.len() - 1];
        Self { pts: points, seg_len, cum, total }
    }

    /// (point, unit tangent) at station `s`.
    pub fn at(&self, s: f64) -> ((f64, f64), (f64, f64)) {
        let s = s.clamp(0.0, self.total);
        let mut i = partition_point(&self.cum, |c| *c <= s);
        i = i.saturating_sub(1);
        if self.seg_len.is_empty() {
            return ((self.pts[0]), (1.0, 0.0));
        }
        let i = i.min(self.seg_len.len() - 1);
        let length = self.seg_len[i];
        let t = if length <= 1e-12 { 0.0 } else { (s - self.cum[i]) / length };
        let (a, b) = (self.pts[i], self.pts[i + 1]);
        let x = a.0 + (b.0 - a.0) * t;
        let y = a.1 + (b.1 - a.1) * t;
        let tangent = if length > 1e-12 {
            ((b.0 - a.0) / length, (b.1 - a.1) / length)
        } else {
            (1.0, 0.0)
        };
        ((x, y), tangent)
    }

    /// Tangent over a window, avoiding direction reversals inside it: a
    /// central difference cancels exactly on a U-turn, so a block splits
    /// the window and the one-sided difference on the current side is used.
    pub fn tangent_at(&self, s: f64, blocks: &[f64]) -> (f64, f64) {
        self.tangent_at_window(s, TANGENT_WINDOW_M, blocks)
    }

    pub fn tangent_at_window(&self, s: f64, window: f64, blocks: &[f64]) -> (f64, f64) {
        let mut lo = (s - window).max(0.0);
        let mut hi = (s + window).min(self.total);
        for &block in blocks {
            if lo < block && block < s {
                lo = lo.max(block);
            } else if s <= block && block < hi {
                hi = hi.min(block);
            }
        }
        let (p1, _) = self.at(lo);
        let (p2, _) = self.at(hi);
        let (dx, dy) = (p2.0 - p1.0, p2.1 - p1.1);
        let norm = dx.hypot(dy);
        if norm > 1e-9 {
            (dx / norm, dy / norm)
        } else {
            self.at(s).1
        }
    }

    /// Station of a vertex index (the cumulative length at that vertex).
    pub fn pts_index_station(&self, index: usize) -> f64 {
        self.cum[index.min(self.cum.len() - 1)]
    }

    /// Project a point onto the polyline and return its station.
    pub fn nearest_s(&self, p: (f64, f64)) -> f64 {
        let mut best_s = 0.0;
        let mut best_d = f64::INFINITY;
        for i in 0..self.pts.len().saturating_sub(1) {
            let (a, b) = (self.pts[i], self.pts[i + 1]);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let ll = dx * dx + dy * dy;
            if ll <= 1e-18 {
                continue;
            }
            let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / ll).clamp(0.0, 1.0);
            let (fx, fy) = (a.0 + t * dx, a.1 + t * dy);
            let d = (p.0 - fx).hypot(p.1 - fy);
            if d < best_d {
                best_d = d;
                best_s = self.cum[i] + t * self.seg_len[i];
            }
        }
        best_s
    }
}

fn partition_point(slice: &[f64], pred: impl Fn(&f64) -> bool) -> usize {
    slice.partition_point(pred)
}

/// (vertex index, signed turn, incoming length, outgoing length).
fn vertex_turns(center: &Centerline) -> Vec<(usize, f64, f64, f64)> {
    let mut out = vec![];
    for i in 1..center.pts.len().saturating_sub(1) {
        let (a, b, c) = (center.pts[i - 1], center.pts[i], center.pts[i + 1]);
        let (l1, l2) = (center.seg_len[i - 1], center.seg_len[i]);
        if l1 <= 1e-9 || l2 <= 1e-9 {
            continue;
        }
        let v1 = ((b.0 - a.0) / l1, (b.1 - a.1) / l1);
        let v2 = ((c.0 - b.0) / l2, (c.1 - b.1) / l2);
        let cross = v1.0 * v2.1 - v1.1 * v2.0;
        let dot = v1.0 * v2.0 + v1.1 * v2.1;
        out.push((i, cross.atan2(dot), l1, l2));
    }
    out
}

fn offset_point(center: &Centerline, s: f64, lat: f64, blocks: &[f64]) -> (f64, f64) {
    let (point, _) = center.at(s);
    let tangent = center.tangent_at(s, blocks);
    (point.0 + tangent.1 * lat, point.1 - tangent.0 * lat)
}

/// Half circle joining the two lanes when the route reverses: the runner
/// overshoots and comes back on the other lane, sweeping through the point
/// ahead rather than bouncing back.
fn turn_arc(center: &Centerline, station: f64, lat: f64, blocks: &[f64]) -> Vec<(f64, f64)> {
    let (cxy, _) = center.at(station);
    let tangent = center.tangent_at_window(station - 1e-3, TANGENT_WINDOW_M, blocks);
    let normal = (tangent.1, -tangent.0);
    let radius = lat.abs().max(1e-6);
    let start = (cxy.0 + normal.0 * lat, cxy.1 + normal.1 * lat);
    let angle0 = (start.1 - cxy.1).atan2(start.0 - cxy.0);
    let ahead = tangent.1.atan2(tangent.0);
    // Of the two half circles, keep the one whose middle is ahead.
    let sweep = if (angle0 + std::f64::consts::PI / 2.0 - ahead).cos() >= 0.0 {
        std::f64::consts::PI
    } else {
        -std::f64::consts::PI
    };
    let steps = ((sweep.abs() * radius / ARC_STEP_M).ceil() as usize).max(6);
    let mut out = vec![];
    for i in 1..=steps {
        let angle = angle0 + sweep * i as f64 / steps as f64;
        out.push((cxy.0 + angle.cos() * radius, cxy.1 + angle.sin() * radius));
    }
    out
}

/// Arc tangent to the right lane before and after a corner.
///
/// `a_turn` is the half width used at this corner (it shrinks when the legs
/// are short). The centre is the road-width square's vertex on the inside
/// of the turn; the radius grows by `lane_mag` on a left turn because the
/// runner is on the outside lane there. Returns (s_in, s_out, points).
fn corner_arc(
    center: &Centerline,
    index: usize,
    turn: f64,
    a_turn: f64,
    lane_mag: f64,
) -> (f64, f64, Vec<(f64, f64)>) {
    let (jx, jy) = center.pts[index];
    let prev_p = center.pts[index - 1];
    let next_p = center.pts[index + 1];
    let (l1, l2) = (center.seg_len[index - 1], center.seg_len[index]);
    let u = ((jx - prev_p.0) / l1, (jy - prev_p.1) / l1);
    let v = ((next_p.0 - jx) / l2, (next_p.1 - jy) / l2);
    // Inside normals of both roads: left for a left turn, right for a right one.
    let side = if turn > 0.0 { 1.0 } else { -1.0 };
    let n_in = (-u.1 * side, u.0 * side);
    let n_out = (-v.1 * side, v.0 * side);
    let cos_turn = turn.abs().cos();
    // Inside lane of a right turn (radius a - d); outside lane of a left
    // turn, which swings wide (radius a + d).
    let radius = (a_turn * (1.0 + cos_turn) + side * lane_mag).max(1e-6);
    let cx = jx + a_turn * (n_in.0 + n_out.0);
    let cy = jy + a_turn * (n_in.1 + n_out.1);
    let p = (cx - radius * n_in.0, cy - radius * n_in.1);
    let q = (cx - radius * n_out.0, cy - radius * n_out.1);
    let angle0 = (p.1 - cy).atan2(p.0 - cx);
    let steps = ((turn.abs() * radius / ARC_STEP_M).ceil() as usize)
        .max((turn.abs() / 8.0_f64.to_radians()).ceil() as usize)
        .max(4);
    let mut arc_pts = vec![p];
    for i in 1..=steps {
        let angle = angle0 + turn * i as f64 / steps as f64;
        arc_pts.push((cx + angle.cos() * radius, cy + angle.sin() * radius));
    }
    let last = arc_pts.len() - 1;
    arc_pts[last] = q;
    let s_in = center.cum[index] - a_turn * turn.abs().sin();
    let s_out = center.cum[index] + a_turn * turn.abs().sin();
    (s_in, s_out, arc_pts)
}

/// Round every corner that is not a U-turn.
///
/// A corner too sharp for its square is left to the plain lane path. Sharp
/// corners always get an arc (the lane would otherwise cusp); gentle bends
/// only when they stand out from their neighbours, so a ring road is not
/// scalloped by one arc per vertex.
#[allow(clippy::too_many_arguments)]
fn build_corners(
    center: &Centerline,
    turns: &[(usize, f64, f64, f64)],
    reversals: &[f64],
    half_width: f64,
    preferred: f64,
) -> Vec<Corner> {
    let mut specs: Vec<(f64, usize, f64, f64, f64)> = turns
        .iter()
        .filter(|&&(_i, turn, _l1, _l2)| {
            CORNER_MIN_ANGLE_RAD <= turn.abs() && turn.abs() < REVERSAL_ANGLE_RAD
        })
        .map(|&(i, turn, l1, l2)| (center.cum[i], i, turn, l1, l2))
        .collect();
    specs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    if specs.is_empty() {
        return vec![];
    }
    let bend: std::collections::HashMap<usize, f64> = turns
        .iter()
        .map(|&(i, turn, _l1, _l2)| (i, turn.abs()))
        .collect();
    specs.retain(|&(_s, i, turn, _l1, _l2)| {
        turn.abs() >= SHARP_CORNER_RAD
            || turn.abs()
                >= CORNER_PEAK_RATIO
                    * bend.get(&(i.wrapping_sub(1))).copied().unwrap_or(0.0).max(
                        bend.get(&(i + 1)).copied().unwrap_or(0.0),
                    )
    });
    if specs.is_empty() {
        return vec![];
    }
    // Walk corner vertices and U-turn stations together, in route order.
    let mut markers: Vec<(f64, u8, f64, usize, f64, f64)> = specs
        .iter()
        .map(|&(s, i, turn, l1, l2)| (s, 0u8, turn, i, l1, l2))
        .chain(reversals.iter().map(|&r| (r, 1u8, 0.0, usize::MAX, 0.0, 0.0)))
        .collect();
    markers.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let stations: Vec<f64> = markers.iter().map(|m| m.0).collect();
    let mut corners = vec![];
    for k in 0..markers.len() {
        let (s_j, kind, turn, index, l1, l2) = markers[k];
        if kind == 1 {
            continue;
        }
        let gap_prev = s_j - if k == 0 { 0.0 } else { stations[k - 1] };
        let gap_next = (if k + 1 < stations.len() { stations[k + 1] } else { center.total })
            - s_j;
        let sin_turn = turn.abs().sin().max(1e-6);
        // The arc's tangent points must stay on the segments that meet at
        // the corner, so the adjacent segments bound the square as well.
        let a_turn = half_width
            .min(0.5 * gap_prev / sin_turn)
            .min(0.5 * gap_next / sin_turn)
            .min(l1 / sin_turn)
            .min(l2 / sin_turn);
        let cos_turn = turn.abs().cos();
        let base = a_turn * (1.0 + cos_turn);
        let lane_mag = if turn < 0.0 {
            // Right turn: inside lane, radius shrinks by the lane offset;
            // keep it above the floor.
            if base < MIN_TURN_RADIUS_M + 1e-9 {
                continue;
            }
            preferred.min(base - MIN_TURN_RADIUS_M).max(0.0)
        } else {
            // Left turn: outside lane, radius a + d.
            preferred
        };
        let (s_in, s_out, points) = corner_arc(center, index, turn, a_turn, lane_mag);
        corners.push(Corner { s_in, s_out, lane: lane_mag, points });
    }
    corners
}

/// Fade the heading wander out at the exact arc endpoints and the ends.
fn noise_scale(s: f64, corners: &[Corner], total: f64) -> f64 {
    let mut scale: f64 = 1.0;
    for c in corners {
        if c.s_in <= s && s <= c.s_out {
            return 0.0;
        }
        let d = (s - c.s_in).abs().min((s - c.s_out).abs());
        if d < NOISE_ZONE_M {
            scale = scale.min(smoothstep(d / NOISE_ZONE_M));
        }
    }
    if s < END_FADE_M {
        scale = scale.min(smoothstep(s / END_FADE_M));
    }
    if total - s < END_FADE_M {
        scale = scale.min(smoothstep((total - s) / END_FADE_M));
    }
    scale
}

/// Lane offset at a station; a tight right-turn arc narrows it slightly.
fn lane_target(s: f64, corners: &[Corner], preferred: f64) -> f64 {
    let mut target = preferred;
    for c in corners {
        if c.lane >= preferred - 1e-9 {
            continue;
        }
        if c.s_in <= s && s <= c.s_out {
            return c.lane;
        }
        let d = (s - c.s_in).abs().min((s - c.s_out).abs());
        if d < NOISE_ZONE_M {
            let w = smoothstep(d / NOISE_ZONE_M);
            target = target.min(c.lane + (preferred - c.lane) * w);
        }
    }
    target
}

fn segment_distance(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let ll = dx * dx + dy * dy;
    if ll <= 1e-18 {
        return (p.0 - a.0).hypot(p.1 - a.1);
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / ll).clamp(0.0, 1.0);
    (p.0 - (a.0 + t * dx)).hypot(p.1 - (a.1 + t * dy))
}

/// Signed perpendicular distance of `p` to the centerline (right positive).
fn signed_perp(p: (f64, f64), center: &Centerline) -> f64 {
    let mut best_abs = f64::INFINITY;
    let mut best_sign = 0.0;
    for i in 0..center.pts.len().saturating_sub(1) {
        let (a, b) = (center.pts[i], center.pts[i + 1]);
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let ll = dx * dx + dy * dy;
        if ll <= 1e-18 {
            continue;
        }
        let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / ll).clamp(0.0, 1.0);
        let (fx, fy) = (a.0 + t * dx, a.1 + t * dy);
        let d = (p.0 - fx).hypot(p.1 - fy);
        if d < best_abs {
            best_abs = d;
            // cross of tangent x (p - a): positive when p is left of the
            // directed segment, so right side is negative cross.
            let cross = dx * (p.1 - a.1) - dy * (p.0 - a.0);
            best_sign = if cross < 0.0 {
                1.0
            } else if cross > 0.0 {
                -1.0
            } else {
                0.0
            };
        }
    }
    best_sign * best_abs
}

fn ring_distance(p: (f64, f64), ring: &[(f64, f64)]) -> f64 {
    let n = ring.len();
    (0..n)
        .map(|i| segment_distance(p, ring[i], ring[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min)
}

fn compact_controls(controls: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = vec![];
    for (s, value) in controls {
        if let Some(last) = out.last_mut() {
            if (s - last.0).abs() < 1e-9 {
                *last = (s, value);
                continue;
            }
        }
        out.push((s, value));
    }
    out
}

/// +1 when the runner's right-hand side points into the track infield.
fn track_inner_sign(center: &Centerline, ring: &[(f64, f64)], station: f64) -> f64 {
    let (_, tangent) = center.at(center.total.min(station + 0.5));
    let (p, _) = center.at(station);
    let probe = (p.0 + tangent.1 * 1.5, p.1 - tangent.0 * 1.5);
    if point_in_polygon(probe.0, probe.1, ring) { 1.0 } else { -1.0 }
}

/// Signed lane offset for a standard track lane, counted from the infield.
///
/// Lane 1 is the innermost: a standard 400 m track has eight 1.22 m lanes,
/// centres 0.61, 1.83, ..., 9.15 m out from the inner edge. Clamped to the
/// walkable margin in case a caller uses a narrower road width.
fn track_lane_offset(index: i64, inner_sign: f64, lat_max: f64) -> f64 {
    let half_band = TRACK_LANE_COUNT as f64 * TRACK_LANE_WIDTH_M / 2.0;
    let centre = (index as f64 - 0.5) * TRACK_LANE_WIDTH_M;
    let value = inner_sign * (half_band - centre);
    value.clamp(-lat_max, lat_max)
}

/// Signed lane targets for the running track: the runner enters in the
/// ordinary right-side lane, then each passage of the northernmost entrance
/// picks one of the eight lanes and the swap ramps over a few metres.
#[allow(clippy::too_many_arguments)]
fn track_lane_zones(
    center: &Centerline,
    ring: &[(f64, f64)],
    decision: Option<(f64, f64)>,
    preferred: f64,
    lat_max: f64,
    corners: &[Corner],
    seed: u64,
) -> Vec<TrackZone> {
    let Some(decision) = decision else { return vec![] };
    if ring.len() < 3 {
        return vec![];
    }
    let xs: Vec<f64> = ring.iter().map(|p| p.0).collect();
    let ys: Vec<f64> = ring.iter().map(|p| p.1).collect();
    let (x0, x1) = (xs.iter().cloned().fold(f64::INFINITY, f64::min) - TRACK_TOL_M,
                    xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max) + TRACK_TOL_M);
    let (y0, y1) = (ys.iter().cloned().fold(f64::INFINITY, f64::min) - TRACK_TOL_M,
                    ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max) + TRACK_TOL_M);
    let step = 2.0;
    let count = ((center.total / step).ceil() as usize).max(1);
    let mut on_track = vec![false; count + 1];
    for (i, flag) in on_track.iter_mut().enumerate() {
        let s = center.total.min(i as f64 * step);
        let (p, _) = center.at(s);
        *flag = x0 <= p.0
            && p.0 <= x1
            && y0 <= p.1
            && p.1 <= y1
            && ring_distance(p, ring) <= TRACK_TOL_M;
    }
    let mut runs: Vec<(f64, f64)> = vec![];
    let mut i = 0;
    while i <= count {
        if !on_track[i] {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 <= count && on_track[j + 1] {
            j += 1;
        }
        runs.push((i as f64 * step, center.total.min(j as f64 * step)));
        i = j + 1;
    }
    if runs.is_empty() {
        return vec![];
    }
    let mut rng = StrollRng::new(seed ^ 0x5EED);
    let mut zones = vec![];
    for (mut start, end) in runs {
        // A corner arc at the track entrance owns its stretch of the path.
        for c in corners {
            if c.s_in - 1e-9 <= start && start <= c.s_out + 1e-9 {
                start = end.min(c.s_out + 1.0);
            }
        }
        if end - start < 2.0 {
            continue;
        }
        // One decision per passage of the northern entrance.
        let mut decisions: Vec<f64> = vec![];
        let mut last_hit = -1e9;
        let mut s = start;
        while s <= end + 1e-9 {
            let (p, _) = center.at(s);
            if dist(p, decision) <= TRACK_DECISION_TOL_M {
                if s - last_hit > 2.0 * TRACK_DECISION_TOL_M
                    && start + 3.0 < s
                    && s < end - 2.0
                {
                    decisions.push(s);
                }
                last_hit = s;
            }
            s += step;
        }
        // Enter in the normal lane, pick a track lane straight away, then
        // re-pick once per passage of the northern entrance.
        let mut inner_sign = track_inner_sign(center, ring, start);
        let entry = track_lane_offset(
            rng.randrange(1, TRACK_LANE_COUNT),
            inner_sign,
            lat_max,
        );
        let mut controls: Vec<(f64, f64)> = vec![
            (start, lane_target(start, corners, preferred)),
            (end.min(start + TRACK_LANE_RAMP_M), entry),
        ];
        let mut prev = entry;
        for station in decisions {
            inner_sign = track_inner_sign(center, ring, station);
            let value = track_lane_offset(
                rng.randrange(1, TRACK_LANE_COUNT),
                inner_sign,
                lat_max,
            );
            controls.push((station, prev));
            controls.push((end.min(station + TRACK_LANE_RAMP_M), value));
            prev = value;
        }
        controls.push((end, prev));
        controls.push((center.total.min(end + TRACK_LANE_RAMP_M), preferred));
        let controls = compact_controls(controls);
        zones.push(TrackZone {
            s0: controls[0].0,
            s1: controls[controls.len() - 1].0,
            controls,
        });
    }
    zones
}

/// Signed lane target at `s`, or `None` when the path is not on the track.
fn track_lane_value(s: f64, zones: &[TrackZone]) -> Option<f64> {
    for z in zones {
        if z.s0 - 1e-9 <= s && s <= z.s1 + 1e-9 {
            let stations: Vec<f64> = z.controls.iter().map(|c| c.0).collect();
            let mut i = partition_point(&stations, |st| *st <= s);
            i = i.saturating_sub(1).min(z.controls.len() - 2);
            let (a, va) = z.controls[i];
            let (b, vb) = z.controls[i + 1];
            if b - a <= 1e-9 {
                return Some(vb);
            }
            return Some(va + (vb - va) * smoothstep((s - a) / (b - a)));
        }
    }
    None
}

fn path_len(points: &[(f64, f64)]) -> f64 {
    points.windows(2).map(|w| dist(w[0], w[1])).sum()
}

/// Ramer-Douglas-Peucker: keep the shape, drop redundant straights.
fn rdp(points: &[(f64, f64)], eps: f64) -> Vec<(f64, f64)> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut keep = vec![false; points.len()];
    keep[0] = true;
    keep[points.len() - 1] = true;
    let mut stack = vec![(0usize, points.len() - 1)];
    while let Some((i, j)) = stack.pop() {
        if j <= i + 1 {
            continue;
        }
        let (ax, ay) = points[i];
        let (bx, by) = points[j];
        let (dx, dy) = (bx - ax, by - ay);
        let norm2 = dx * dx + dy * dy;
        let mut best = -1.0;
        let mut split = i;
        for k in i + 1..j {
            let (px, py) = (points[k].0 - ax, points[k].1 - ay);
            let d = if norm2 <= 1e-18 {
                px.hypot(py)
            } else {
                let t = ((px * dx + py * dy) / norm2).clamp(0.0, 1.0);
                (px - t * dx).hypot(py - t * dy)
            };
            if d > best {
                best = d;
                split = k;
            }
        }
        if best > eps {
            keep[split] = true;
            stack.push((i, split));
            stack.push((split, j));
        }
    }
    points
        .iter()
        .zip(keep)
        .filter(|(_, kept)| *kept)
        .map(|(p, _)| *p)
        .collect()
}

/// Build the right-side stroll path for a route centerline.
///
/// The walk's knot spacing is a geometry constant (one location interval at
/// the default cruise pace); it deliberately does not track the adjustable
/// run speed, so the lane layout stays stable across parameter changes.
/// `anchors` (checkpoints and the start) only shape the plan's station list
/// (the scheduler's capture-radius dwells); the path itself stays on the
/// right lane and never bends toward them.
pub fn build_stroll_path(
    route_points: &[(f64, f64)],
    seed: u64,
    anchors: &[(f64, f64)],
    track_ring: &[(f64, f64)],
    track_decision: Option<(f64, f64)>,
) -> StrollPath {
    let _ = anchors; // station shaping happens in the scheduler, not here
    let pts = rdp(&dedupe(route_points), CENTER_SIMPLIFY_M);
    if pts.len() < 2 {
        return StrollPath {
            lat_offsets: pts.iter().map(|_| 0.0).collect(),
            points: pts,
            total_m: 0.0,
            step_m: 0.0,
            reversals: 0,
        };
    }

    let center = Centerline::new(pts);
    let step_m = STROLL_STEP_M.max(0.05);
    let half = HALF_ROAD_WIDTH_M;
    let lat_min = EDGE_MARGIN_M.min(half * 0.5);
    let lat_max = (half - EDGE_MARGIN_M).max(lat_min);
    let preferred = RIGHT_PREFERRED_M.min(lat_max);

    let turns = vertex_turns(&center);
    let mut reversals: Vec<f64> = turns
        .iter()
        .filter(|&&(_i, turn, _l1, _l2)| turn.abs() >= REVERSAL_ANGLE_RAD)
        .map(|&(i, _turn, _l1, _l2)| center.cum[i])
        .collect();
    reversals.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let corners = build_corners(&center, &turns, &reversals, half, preferred);
    let track_zones = track_lane_zones(
        &center,
        track_ring,
        track_decision,
        preferred,
        lat_max,
        &corners,
        seed,
    );
    let mut rng = StrollRng::new(seed);
    let max_rad = HEADING_MAX_DEG.to_radians();

    // Heading noise is drawn once per location interval and interpolated,
    // so the wander is continuous instead of stepping at every update.
    let knots = (center.total / step_m) as usize + 2;
    let thetas: Vec<f64> = (0..knots).map(|_| rng.uniform(-max_rad, max_rad)).collect();

    let theta_at = |s: f64| -> f64 {
        let k = s / step_m;
        let i = ((k as usize).min(knots.saturating_sub(2))).max(0);
        let frac = k - i as f64;
        let weight = 0.5 - 0.5 * (std::f64::consts::PI * frac).cos();
        thetas[i] + (thetas[i + 1] - thetas[i]) * weight
    };

    let ds = SAMPLE_M.min(step_m / 4.0).max(0.2);

    // Schedule the events (corner arcs and U-turn loops) in route order.
    let mut events: Vec<(f64, u8, usize)> = corners
        .iter()
        .enumerate()
        .map(|(ci, c)| (c.s_in, 0u8, ci))
        .collect();
    events.extend(reversals.iter().map(|&st| (st, 1u8, usize::MAX)));
    events.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    let mut event_index = 0;
    let mut dev = rng.uniform(-1.0, 1.0) * NOISE_MAX_M;

    let mut dense: Vec<(f64, f64)> = vec![center.pts[0]];

    let mut s = 0.0;
    let limit = (center.total / ds) as usize + 2;
    let mut guard = 0;
    while s < center.total - 1e-9 && guard < limit * 2 + 16 {
        guard += 1;
        let s2 = center.total.min(s + ds);

        if event_index < events.len() && events[event_index].0 <= s2 + 1e-9 {
            let (station, kind, ci) = events[event_index];
            event_index += 1;
            if kind == 0 {
                // Corner: the arc replaces the lane path around the junction.
                for &p in &corners[ci].points {
                    push(&mut dense, p);
                }
                s = corners[ci].s_out;
            } else {
                // U-turn: join the two lanes with a half circle.
                let lat = (preferred + dev).clamp(lat_min, lat_max);
                push(&mut dense, offset_point(&center, station - 1e-3, lat, &reversals));
                for p in turn_arc(&center, station, lat, &reversals) {
                    push(&mut dense, p);
                }
                s = station;
            }
            continue;
        }

        dev += ds * theta_at(s2).sin();
        dev = dev.clamp(-NOISE_MAX_M, NOISE_MAX_M);

        let track_lane = track_lane_value(s2, &track_zones);
        let base = match track_lane {
            Some(v) => v,
            None => lane_target(s2, &corners, preferred),
        };
        // On the track the runner keeps to the chosen lane; a full
        // road-width wander would smear several lanes into one band.
        let mut noise = noise_scale(s2, &corners, center.total);
        if track_lane.is_some() {
            noise *= TRACK_LANE_NOISE;
        }
        let lane = (base + dev * noise).clamp(-lat_max, lat_max);
        // The start and the finish are on the centerline itself.
        let end = s2.min(center.total - s2);
        let mut lane_final = lane;
        if end < END_FADE_M {
            lane_final *= smoothstep(end / END_FADE_M);
        }
        push(&mut dense, offset_point(&center, s2, lane_final, &reversals));
        s = s2;
    }

    push(&mut dense, center.pts[center.pts.len() - 1]);

    // lat_offsets is the point's actual perpendicular distance to the
    // centerline, re-measured on the finished path: the pushed lane
    // survives straights but arcs and U-turn loops move points off the
    // lane value, so the geometric truth is measured, not carried.
    let simplified = rdp(&dense, SIMPLIFY_M);
    let total = path_len(&simplified);
    let lat_offsets: Vec<f64> = simplified.iter().map(|&p| signed_perp(p, &center)).collect();
    StrollPath {
        points: simplified,
        total_m: total,
        step_m,
        reversals: reversals.len(),
        lat_offsets,
    }
}

fn push(dense: &mut Vec<(f64, f64)>, p: (f64, f64)) {
    if dense.is_empty() || dist(dense[dense.len() - 1], p) > 1e-9 {
        dense.push(p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_line_keeps_to_the_right_lane() {
        let pts = vec![(0.0, 0.0), (100.0, 0.0)];
        let sp = build_stroll_path(&pts, 1, &[], &[], None);
        assert!(sp.points.len() >= 2);
        // Every point rides right of the centerline (y negative, heading east)
        // except the faded endpoints, which collapse onto the centerline.
        for (i, p) in sp.points.iter().enumerate() {
            let t = i as f64 / (sp.points.len() - 1) as f64;
            if t > 0.2 && t < 0.8 {
                assert!(p.1 < 0.0, "point {i} not on the right lane: {p:?}");
            }
        }
    }

    #[test]
    fn wander_stays_within_the_road() {
        let pts = vec![(0.0, 0.0), (200.0, 0.0)];
        let sp = build_stroll_path(&pts, 7, &[], &[], None);
        for p in &sp.points {
            assert!(p.1.abs() <= HALF_ROAD_WIDTH_M + 1.0, "{p:?}");
        }
    }
}
