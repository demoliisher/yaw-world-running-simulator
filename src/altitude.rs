//! Altitude profile along a planned route.
//!
//! Matches Python `routing/altitude.py`. Every road vertex carries an
//! absolute altitude in the coordinate's third element (metres). A fix's
//! base altitude is its orthogonal projection's interpolated value; the
//! reported altitude adds device jitter plus the parabolic road crown:
//! `U(-0.5, +0.5) + d² / (road_width/2)`.

use std::collections::HashMap;

use serde_json::Value;

use crate::campus_map::CampusMap;
use crate::stroll::{PERIOD_SEC, ROAD_WIDTH_M};

/// Node id -> altitude, for nodes whose source coordinate carried one.
pub fn vertex_altitudes(cmap: &CampusMap) -> HashMap<usize, f64> {
    let mut alts: HashMap<usize, f64> = HashMap::new();
    for feat in &cmap.features {
        let geom = match feat.get("geometry") {
            Some(g) => g,
            None => continue,
        };
        let positions: Vec<&Value> = match geom.get("type").and_then(|t| t.as_str()) {
            Some("LineString") => geom
                .get("coordinates")
                .and_then(|c| c.as_array())
                .map(|a| a.iter().collect())
                .unwrap_or_default(),
            Some("Polygon") => geom
                .get("coordinates")
                .and_then(|c| c.as_array())
                .map(|a| {
                    a.iter()
                        .flat_map(|ring| ring.as_array().map(|r| r.iter().collect::<Vec<_>>()).unwrap_or_default())
                        .collect()
                })
                .unwrap_or_default(),
            _ => continue,
        };
        for pos in positions {
            let arr = match pos.as_array() {
                Some(a) if a.len() >= 3 => a,
                _ => continue,
            };
            let (Some(lon), Some(lat), Some(alt)) = (
                arr[0].as_f64(),
                arr[1].as_f64(),
                arr[2].as_f64(),
            ) else {
                continue;
            };
            let key = ((lon * 1e7).round() as i64, (lat * 1e7).round() as i64);
            // The node index lives inside the map's private build state;
            // re-derive it by nearest coordinate match on the built graph.
            if let Some(&idx) = cmap.node_index.get(&key) {
                alts.entry(idx).or_insert(alt);
            }
        }
    }
    alts
}

/// Base altitude at any station of a route, plus the jittered report.
#[derive(Debug, Clone)]
pub struct RouteAltitude {
    rng_state: u64,
    width: f64,
    flat: Option<f64>,
    spans: Vec<(f64, f64, f64, f64)>, // (s0, s1, alt0, alt1)
}

impl RouteAltitude {
    pub fn new(cmap: &CampusMap, path_xy: &[(f64, f64)]) -> Self {
        Self::with_alts(cmap, path_xy, &vertex_altitudes(cmap))
    }

    pub fn with_alts(
        cmap: &CampusMap,
        path_xy: &[(f64, f64)],
        alts: &HashMap<usize, f64>,
    ) -> Self {
        let mut prof = Self {
            rng_state: 0x243F6A8885A308D3, // fixed stream: altitude noise
            width: ROAD_WIDTH_M,
            flat: None,
            spans: vec![],
        };
        if alts.is_empty() {
            return prof;
        }
        // One altitude sample per centerline vertex: the nearest node that
        // carries one; vertices without data inherit the previous sample.
        let mut samples: Vec<(f64, f64)> = vec![]; // (s, alt)
        let mut s = 0.0;
        for w in path_xy.windows(2) {
            if let Some(alt) = prof.nearest_alt(cmap, alts, w[0].0, w[0].1) {
                samples.push((s, alt));
            }
            s += (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
        }
        if let Some(last) = path_xy.last() {
            if let Some(alt) = prof.nearest_alt(cmap, alts, last.0, last.1) {
                samples.push((s, alt));
            }
        }
        if samples.is_empty() {
            return prof;
        }
        // Fill a leading gap: the start inherits the first known altitude.
        if samples[0].0 > 1e-9 {
            let first = samples[0].1;
            samples.insert(0, (0.0, first));
        }
        if samples.len() < 2 {
            prof.flat = Some(samples[0].1);
            return prof;
        }
        for w in samples.windows(2) {
            let ((s0, a0), (s1, a1)) = (w[0], w[1]);
            if s1 - s0 > 1e-9 {
                prof.spans.push((s0, s1, a0, a1));
            }
        }
        prof
    }

    /// Altitude of the road vertex nearest to (x, y) in planar metres.
    fn nearest_alt(
        &self,
        cmap: &CampusMap,
        alts: &HashMap<usize, f64>,
        x: f64,
        y: f64,
    ) -> Option<f64> {
        let mut best_d = f64::INFINITY;
        let mut best_alt = None;
        for (&nid, &alt) in alts {
            let (cx, cy) = cmap.coords[nid];
            let d = (cx - x) * (cx - x) + (cy - y) * (cy - y);
            if d < best_d {
                best_d = d;
                best_alt = Some(alt);
            }
        }
        best_alt
    }

    fn rng_uniform(&mut self, lo: f64, hi: f64) -> f64 {
        // xorshift64* like the other streams.
        let mut x = self.rng_state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.rng_state = x;
        let v = x.wrapping_mul(0x2545F4914F6CDD1D);
        let u = (v >> 11) as f64 / (1u64 << 53) as f64;
        lo + (hi - lo) * u
    }

    pub fn available(&self) -> bool {
        !self.spans.is_empty() || self.flat.is_some()
    }

    /// Base altitude (m) at station s (linear between samples).
    pub fn base_at(&self, s: f64) -> Option<f64> {
        if let Some(f) = self.flat {
            return Some(f);
        }
        for &(s0, s1, a0, a1) in &self.spans {
            if s <= s1 + 1e-9 {
                let f = (s - s0) / (s1 - s0);
                return Some(a0 + (a1 - a0) * f);
            }
        }
        self.spans.last().map(|&(_s0, _s1, _a0, a1)| a1)
    }

    /// Reported altitude: base + U(-0.5, +0.5) + the parabolic road crown.
    pub fn jittered(&mut self, s: f64, perp_m: f64) -> Option<f64> {
        let base = self.base_at(s)?;
        let d = perp_m.max(0.0);
        Some(base + self.rng_uniform(-0.5, 0.5) + d * d / (self.width / 2.0))
    }
}

/// (station_m, base_altitude) samples along the route for the chart.
pub fn profile_series(cmap: &CampusMap, path_xy: &[(f64, f64)]) -> Vec<(f64, f64)> {
    profile_series_interval(cmap, path_xy, 10.0)
}

pub fn profile_series_interval(
    cmap: &CampusMap,
    path_xy: &[(f64, f64)],
    interval_m: f64,
) -> Vec<(f64, f64)> {
    let prof = RouteAltitude::new(cmap, path_xy);
    if !prof.available() || path_xy.is_empty() {
        return vec![];
    }
    let total: f64 = path_xy
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum();
    let n = ((total / interval_m) as usize).max(1);
    (0..=n)
        .map(|i| {
            let s = total * i as f64 / n as f64;
            (s, prof.base_at(s).unwrap_or(0.0))
        })
        .collect()
}

/// (station_m, reported_altitude) at the official 5 s fix cadence.
///
/// Each fix sits on the stroll path at the walked distance of its 5 s tick.
/// `perp_at` supplies the fix's true perpendicular distance to the
/// centerline; `distance_at` maps wall time to distance (the plan's).
pub fn simulated_series(
    cmap: &CampusMap,
    path_xy: &[(f64, f64)],
    perp_at: Option<&dyn Fn(f64) -> f64>,
    distance_at: Option<&dyn Fn(f64) -> f64>,
) -> Vec<(f64, f64)> {
    let mut prof = RouteAltitude::new(cmap, path_xy);
    if !prof.available() || path_xy.len() < 2 {
        return vec![];
    }
    let total: f64 = path_xy
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum();
    if total <= 0.0 {
        return vec![];
    }
    let mut out = vec![];
    let mut n_fixes = 0u64;
    loop {
        let s = match distance_at {
            Some(f) => total.min(f(n_fixes as f64 * PERIOD_SEC)),
            None => total,
        };
        let perp = match perp_at {
            Some(f) => f(s).abs(),
            None => prof.rng_uniform(-1.0, 1.0).abs() * (prof.width / 2.0),
        };
        out.push((s, prof.jittered(s, perp).unwrap_or(0.0)));
        if s >= total - 1e-9 || n_fixes as f64 * PERIOD_SEC > 6.0 * 3600.0 {
            break;
        }
        n_fixes += 1;
    }
    out
}

/// Signed perpendicular distance at a station of the walked polyline.
///
/// `lat_offsets` are the stroll path's per-point lateral offsets; the
/// lookup walks the polyline cumulatively and interpolates linearly.
pub struct PerpLookup {
    cum: Vec<f64>,
    total: f64,
    offs: Vec<f64>,
}

impl PerpLookup {
    pub fn new(path_xy: &[(f64, f64)], lat_offsets: &[f64]) -> Self {
        let mut cum = vec![0.0];
        for w in path_xy.windows(2) {
            cum.push(cum[cum.len() - 1] + (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1));
        }
        let total = if cum.is_empty() { 0.0 } else { cum[cum.len() - 1] };
        let mut offs = lat_offsets.to_vec();
        offs.resize(path_xy.len(), 0.0);
        Self { cum, total, offs }
    }

    pub fn at(&self, s: f64) -> f64 {
        if self.total <= 0.0 || self.offs.is_empty() {
            return 0.0;
        }
        let t = s.clamp(0.0, self.total);
        // Binary search for the bracketing span.
        let mut i = self.cum.partition_point(|&c| c <= t);
        i = i.saturating_sub(1).min(self.cum.len().saturating_sub(2));
        let (lo, hi) = (i, i + 1);
        if self.cum[hi] - self.cum[lo] <= 1e-12 {
            return self.offs[hi.min(self.offs.len() - 1)];
        }
        let f = (t - self.cum[lo]) / (self.cum[hi] - self.cum[lo]);
        let (va, vb) = (self.offs[lo.min(self.offs.len() - 1)], self.offs[hi.min(self.offs.len() - 1)]);
        va + (vb - va) * f
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perp_lookup_interpolates() {
        let path = vec![(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)];
        let lk = PerpLookup::new(&path, &[1.0, 3.0, 1.0]);
        assert!((lk.at(5.0) - 2.0).abs() < 1e-9);
        assert!((lk.at(0.0) - 1.0).abs() < 1e-9);
        assert!((lk.at(20.0) - 1.0).abs() < 1e-9);
        assert!((lk.at(100.0) - 1.0).abs() < 1e-9); // clamped
    }
}
