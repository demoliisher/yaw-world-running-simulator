//! Speed scheduling and cadence derivation for a scoring run.
//!
//! Matches Python `routing/pacing.py`. Four effects shape the speed along
//! the route: the track area factor, stamina & rests, the checkpoint dwell
//! (a random reading spell per checkpoint), and slow spots (corners plus
//! the map's marked junctions). Speed never jumps: the actual speed chases
//! the current target under per-leg acceleration limits drawn from one
//! band, redrawn each time the chase switches between climbing and braking.
//!
//! The parameter table below is the built-in default set: callers override
//! it through [`PhysioParams::with_overrides`] (the `SimParams` facade),
//! never by mutating these constants.

/// Stride length (m) by speed: the median of distance/cadence per 0.5 m/s
/// speed bin, recomputed 2026-12-05 from 84 recorded runs (male 45 / female
/// 39, the cycling account excluded; 10-second windows, `steps`/`speeds`
/// arrays, state==0 rows only). Cadence follows from speed and stride.
const STRIDE_TABLE: [(f64, f64); 9] = [
    (1.0, 0.59),
    (1.5, 0.69),
    (2.0, 0.80),
    (2.5, 0.93),
    (3.0, 1.05),
    (3.5, 1.22),
    (4.0, 1.42),
    (4.5, 1.67),
    (5.0, 2.07),
];

pub const CADENCE_MIN_SPM: f64 = 90.0; // sanity clamp: below this a shuffle
pub const CADENCE_MAX_SPM: f64 = 200.0; // and above this a sprint
pub const DRIFT_PHI: f64 = 0.65; // AR(1): cadence is a slow variable
pub const DRIFT_SIGMA_SPM: f64 = 5.0; // window-to-window cadence scatter

/// Playback multiplier range, in percent of real time (100 = real speed).
pub const PLAYBACK_MIN: i64 = 25;
pub const PLAYBACK_MAX: i64 = 1000;
pub const PLAYBACK_DEFAULT: i64 = 100;

// Gait speeds. The goal is a qualifying record (minRunTime 360 s, validDis
// >= selDistance, effective pace <= 10 min/km, 30 s windows inside the rule
// bands), so the default gait is a ~9'20''/9'50'' run/walk pair. The slider
// tops out just below the rule's speedTop: at 4.20 m/s even the x1.80
// track bonus keeps every 30 s window slower than 2.17 min/km.
pub const WALK_SPEED_MPS: f64 = 1.70;
pub const WALK_SPEED_MIN_MPS: f64 = 60.0; // slider 0.60 m/s, cm/s units
pub const WALK_SPEED_MAX_MPS: f64 = 200.0; // slider 2.00 m/s
pub const RUN_SPEED_DEFAULT_MPS: f64 = 1.80; // the 9'15'' cruise
pub const RUN_SPEED_MIN_MPS: f64 = 20.0; // slider 0.20 m/s
pub const RUN_SPEED_MAX_MPS: f64 = 420.0; // slider 4.20 m/s
pub const TRACK_RUN_FACTOR: f64 = 1.25; // fresh track pace = road pace x this
pub const TRACK_RUN_MIN_PCT: f64 = 100.0; // slider: track bonus x1.00
pub const TRACK_RUN_MAX_PCT: f64 = 180.0; // slider: track bonus x1.80
pub const TRACK_BAND_M: f64 = 5.0; // on-track band half-width

// Stamina pool: sized so a default ~2 km route drains it once — one bout,
// one rest, one slower resume.
pub const STAMINA_DEFAULT_M: f64 = 800.0;
pub const STAMINA_MIN_M: f64 = 100.0;
pub const STAMINA_MAX_M: f64 = 6000.0;

pub const STAMINA_RUN_RATE: f64 = 1.0; // pool metres drained per metre run
pub const STAMINA_TRACK_COST: f64 = 0.5; // track running drains at this
pub const REST_DEFAULT_SEC: f64 = 60.0; // one rest spell, at walking speed
pub const REST_MIN_SEC: f64 = 10.0;
pub const REST_MAX_SEC: f64 = 600.0;
pub const STAMINA_DECAY_DEFAULT: f64 = 0.80; // full mark x this per rest
pub const STAMINA_DECAY_MIN_PCT: f64 = 50.0; // slider: x0.50
pub const STAMINA_DECAY_MAX_PCT: f64 = 95.0; // slider: x0.95

// Acceleration limits: every acceleration or deceleration draws its own
// rate from one band (m/s²), redrawn each time the chase switches.
pub const ACCEL_MIN_MPS2: f64 = 0.5;
pub const ACCEL_MAX_MPS2: f64 = 1.2;

// Endurance fade: a run bout's pace scales with the pool (down to the
// floor when it is empty) and with the pool's current full mark.
pub const FIT_FLOOR: f64 = 0.85;
pub const WAVE_PHI: f64 = 0.65; // AR(1): the pace wobble is a slow variable
pub const WAVE_SIGMA: f64 = 0.03; // ±3% window-to-window pace scatter

// Checkpoint dwell: the runner tags the checkpoint on entering its capture
// radius, glides in, keeps walking while reading the next target (a random
// spell per checkpoint), then ramps back up. The 25 m capture radius is a
// client constant across app versions (it lives in the school mod's rules).
pub const CHECKPOINT_ZONE_M: f64 = 25.0;
pub const CHECKPOINT_GLIDE_FLOOR: f64 = 0.30;
pub const CHECKPOINT_LOITER_RANGE: (f64, f64) = (1.0, 4.0);
pub const CHECKPOINT_LOITER_MIN_SEC: f64 = 0.0;
pub const CHECKPOINT_LOITER_MAX_SEC: f64 = 30.0;

// Slow spots: a sharp path turn and the map's marked junctions cost speed.
// The brake window around each spot is the road's half width; inside a
// spot the target drops to a walk — the acceleration limits do the braking
// and the recovery, so the slowdown is exactly as gentle as the legs.
pub const SLOW_SPOT_RADIUS_M: f64 = crate::stroll::ROAD_WIDTH_M / 2.0;
pub const CORNER_SLOW_DEG: f64 = 30.0; // a turn this sharp brakes for it

pub const DT_SEC: f64 = 5.0; // one plan step = one location interval
pub const MAX_PLAN_SEC: f64 = 6.0 * 3600.0; // hard stop for a schedule

fn clamp(value: f64, lo: f64, hi: f64) -> f64 {
    value.max(lo).min(hi)
}

/// The macroscopic knobs of one run (the built-in defaults).
#[derive(Debug, Clone)]
pub struct PhysioParams {
    pub run_speed_mps: f64,
    pub walk_speed_mps: f64,
    pub stamina_m: f64,
    pub track_bonus: f64,
    pub rest_sec: f64,
    pub stamina_decay: f64,
    /// The dwell band in seconds: each checkpoint draws uniformly from it.
    pub checkpoint_loiter_range: (f64, f64),
}

impl Default for PhysioParams {
    fn default() -> Self {
        Self {
            run_speed_mps: RUN_SPEED_DEFAULT_MPS,
            walk_speed_mps: WALK_SPEED_MPS,
            stamina_m: STAMINA_DEFAULT_M,
            track_bonus: TRACK_RUN_FACTOR,
            rest_sec: REST_DEFAULT_SEC,
            stamina_decay: STAMINA_DECAY_DEFAULT,
            checkpoint_loiter_range: CHECKPOINT_LOITER_RANGE,
        }
    }
}

/// The per-step schedule of a whole walk (one step = DT_SEC, 5 s).
#[derive(Debug, Clone, Default)]
pub struct SpeedPlan {
    /// Metres per step; the sum is the path length.
    pub speed: Vec<f64>,
    /// Gait per step.
    pub running: Vec<bool>,
    /// Spm per step (instantaneous target).
    pub cadence: Vec<f64>,
    /// Cumulative integer steps per step.
    pub steps: Vec<i64>,
    /// Pool remainder per step (metres).
    pub stamina: Vec<f64>,
    /// The pool's full mark per step (decays per rest).
    pub stamina_caps: Vec<f64>,
    /// The pool's initial full mark (metres).
    pub stamina_max: f64,
}

impl SpeedPlan {
    pub fn total_sec(&self) -> f64 {
        self.speed.len() as f64 * DT_SEC
    }

    pub fn total_m(&self) -> f64 {
        self.speed.iter().sum()
    }

    /// Cumulative distance at wall time `t` (linear inside a step).
    pub fn distance_at(&self, t: f64) -> f64 {
        if t <= 0.0 {
            return 0.0;
        }
        let i = (t / DT_SEC) as usize;
        if i >= self.speed.len() {
            return self.total_m();
        }
        let frac = (t - i as f64 * DT_SEC) / DT_SEC;
        let acc: f64 = self.speed[..i].iter().sum();
        acc + self.speed[i] * frac
    }
}

/// Recorded median stride at `speed`, clamped to the table's span.
fn stride_at(speed: f64, scale: f64) -> f64 {
    let v = speed.clamp(STRIDE_TABLE[0].0, STRIDE_TABLE[STRIDE_TABLE.len() - 1].0);
    for w in STRIDE_TABLE.windows(2) {
        let ((v0, s0), (v1, s1)) = (w[0], w[1]);
        if v0 <= v && v <= v1 {
            return (s0 + (s1 - s0) * (v - v0) / (v1 - v0)) * scale;
        }
    }
    STRIDE_TABLE[STRIDE_TABLE.len() - 1].1 * scale
}

/// A seeded xorshift64* source (same family as the stroll RNG).
struct SchedRng(u64);

impl SchedRng {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545F4914F6CDD1D)
    }

    fn random(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.random()
    }

    fn gauss(&mut self, sigma: f64) -> f64 {
        // Box-Muller from two uniforms.
        let u1 = self.random().max(1e-12);
        let u2 = self.random();
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos() * sigma
    }
}

/// Speed and gait at every step of the walk.
///
/// The walk is a polyline already (the stroll path); the scheduler walks
/// it in DT_SEC slices. Checkpoints are tagged on entering their capture
/// radius and hold the runner for a reading spell, the stamina pool
/// switches running/walking with rests, and corners plus marked junctions
/// cost speed.
pub struct SpeedScheduler {
    #[allow(dead_code)] // kept for parity with the Python attribute bag
    physio: PhysioParams,
    rng: SchedRng,
    run_road: f64,   // fresh road pace
    run_track: f64,  // road pace x the track bonus
    walk: f64,
    stamina_max: f64,
    rest_sec: f64,
    stamina_decay: f64,
    zone_m: f64,
    loiter_speed: f64,
    loiter_range: (f64, f64),
    /// Past this station everything is a walk (the walk home).
    walk_from_m: f64,
    /// The record ends here even if the path goes on.
    finish_at_m: f64,
    stride_scale: f64,
    anchor_stations: Vec<f64>,
    track_test: Box<dyn Fn(f64, f64) -> bool>,
    slow_stations: Vec<f64>,
}

impl SpeedScheduler {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        anchor_stations: Vec<f64>,
        track_test: Box<dyn Fn(f64, f64) -> bool>,
        slow_stations: Vec<f64>,
        seed: u64,
        walk_from_m: f64,
        finish_at_m: f64,
        stride_scale: f64,
        physio: PhysioParams,
    ) -> Self {
        let run_road = physio.run_speed_mps.max(1.0);
        let run_track = run_road * physio.track_bonus;
        let walk = physio.walk_speed_mps.min(run_road);
        let loiter_range = physio.checkpoint_loiter_range;
        Self {
            stamina_max: physio.stamina_m.max(60.0),
            rest_sec: clamp(physio.rest_sec, REST_MIN_SEC, REST_MAX_SEC),
            stamina_decay: clamp(
                physio.stamina_decay,
                STAMINA_DECAY_MIN_PCT / 100.0,
                STAMINA_DECAY_MAX_PCT / 100.0,
            ),
            zone_m: CHECKPOINT_ZONE_M,
            loiter_speed: walk,
            loiter_range: (
                clamp(loiter_range.0, CHECKPOINT_LOITER_MIN_SEC, CHECKPOINT_LOITER_MAX_SEC),
                clamp(loiter_range.1, CHECKPOINT_LOITER_MIN_SEC, CHECKPOINT_LOITER_MAX_SEC),
            ),
            walk_from_m,
            finish_at_m,
            stride_scale,
            anchor_stations: anchor_stations.into_iter().filter(|&s| s > 1.0).collect(),
            track_test,
            slow_stations,
            physio,
            rng: SchedRng(seed),
            run_road,
            run_track,
            walk,
        }
    }

    /// One leg's acceleration rate (m/s²), uniform over the band.
    fn draw_rate(&mut self) -> f64 {
        self.rng.uniform(ACCEL_MIN_MPS2, ACCEL_MAX_MPS2)
    }

    /// True inside a slow spot's brake window (half a road width).
    fn in_slow_spot(&self, s: f64) -> bool {
        self.slow_stations
            .iter()
            .any(|&st| (s - st).abs() <= SLOW_SPOT_RADIUS_M)
    }

    /// Slowdown while approaching the next checkpoint or the finish.
    /// One-sided: past an anchor the dwell is over and the factor releases.
    fn approach_factor(&self, s: f64, total: f64) -> f64 {
        let mut factor: f64 = 1.0;
        for &a in &self.anchor_stations {
            if s >= a - self.zone_m {
                continue;
            }
            let d = a - s;
            if d < self.zone_m {
                factor = factor.min((d / self.zone_m).max(CHECKPOINT_GLIDE_FLOOR));
            }
        }
        let d_end = total - s;
        if d_end < self.zone_m {
            factor = factor.min((d_end / self.zone_m).max(CHECKPOINT_GLIDE_FLOOR));
        }
        factor
    }

    /// Build the schedule for a path given as metre coordinates.
    pub fn build(&mut self, path_xy: &[(f64, f64)]) -> SpeedPlan {
        let mut cum = vec![0.0];
        for w in path_xy.windows(2) {
            cum.push(cum[cum.len() - 1] + dist(w[0], w[1]));
        }
        let total = if cum.is_empty() { 0.0 } else { cum[cum.len() - 1] };

        let point_at = |st: f64| -> (f64, f64) {
            let mut k = cum.partition_point(|&c| c < st);
            k = k.saturating_sub(1).min(cum.len().saturating_sub(2));
            let a = path_xy[k];
            let b = path_xy[k + 1];
            let seg = cum[k + 1] - cum[k];
            let f = if seg <= 1e-9 { 0.0 } else { (st - cum[k]) / seg };
            (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
        };

        let mut speeds: Vec<f64> = vec![];
        let mut running: Vec<bool> = vec![];
        let mut stamina_hist: Vec<f64> = vec![];
        let mut caps_hist: Vec<f64> = vec![];
        let mut t = 0.0;
        let mut s = 0.0;
        let dt = DT_SEC;
        let mut stamina_cap = self.stamina_max;
        let mut stamina = stamina_cap;
        let mut v_now = 0.0;
        let mut wave = self.rng.gauss(WAVE_SIGMA);
        let wave_norm = (1.0 - WAVE_PHI * WAVE_PHI).sqrt();
        // Dwell state: the anchor being loitered (None = running freely).
        let mut loiter_idx: Option<usize> = None;
        let mut loiter_left = 0.0;
        let mut loitered: std::collections::HashSet<usize> = std::collections::HashSet::new();
        // Rest state.
        let mut resting = false;
        let mut rest_left = 0.0;
        let mut rest_cap = 0.0;
        // The chase state: +1 up / -1 down / 0 arrived, and this leg's rate.
        let mut chasing = 0i8;
        let mut rate = self.draw_rate();

        while s < total - 1e-9 && t < MAX_PLAN_SEC && s < self.finish_at_m {
            let p = point_at(s);
            let braking = self.in_slow_spot(s);
            let approach = self.approach_factor(s, total);

            // Inside a checkpoint's capture radius the checkpoint counts as
            // tagged: open its dwell exactly once.
            if loiter_idx.is_none() {
                for (k, &a) in self.anchor_stations.iter().enumerate() {
                    if !loitered.contains(&k) && s >= a - self.zone_m {
                        loitered.insert(k);
                        loiter_idx = Some(k);
                        // One draw per checkpoint: the reading spell varies.
                        loiter_left = self.rng.uniform(self.loiter_range.0, self.loiter_range.1);
                        break;
                    }
                }
            }

            let v_target;
            let gait;
            let pool_mode: u8; // 0 hold, 1 run, 2 rest
            let mut on_track = false;
            if let Some(_k) = loiter_idx {
                // Walk on while reading the next target; the position stays
                // on the path so the speed column keeps summing to distance.
                v_target = self.loiter_speed;
                gait = false;
                pool_mode = 0;
            } else if resting {
                rest_left -= dt;
                v_target = self.walk;
                gait = false;
                pool_mode = 2;
            } else {
                on_track = (self.track_test)(p.0, p.1);
                let base = if on_track { self.run_track } else { self.run_road };
                // Endurance shapes the run: a bout fades with the pool, and
                // every rest drops the whole pace one notch.
                let frac = if stamina_cap > 0.0 { stamina / stamina_cap } else { 0.0 };
                let fresh = stamina_cap / self.stamina_max;
                wave = WAVE_PHI * wave + self.rng.gauss(WAVE_SIGMA * wave_norm);
                let mut run_speed = base * fresh
                    * (FIT_FLOOR + (1.0 - FIT_FLOOR) * frac)
                    * (1.0 + wave)
                    * approach;
                run_speed = run_speed.max(self.walk);
                if s >= self.walk_from_m {
                    // Walk home: the run is over, stamina is irrelevant.
                    v_target = (self.walk * approach).max(1e-6);
                    gait = false;
                    pool_mode = 0;
                } else if run_speed > self.walk && !braking {
                    v_target = run_speed;
                    gait = true;
                    pool_mode = 1;
                } else {
                    // Free gait or a slow spot: walk. The acceleration
                    // limits do the braking and the recovery.
                    v_target = (self.walk * approach).max(1e-6);
                    gait = false;
                    pool_mode = 0;
                }
            }

            // Acceleration limits: the speed chases the target, never jumps.
            // Each climb or brake draws its own rate; a switch redraws it.
            if v_target > v_now {
                if chasing <= 0 {
                    chasing = 1;
                    rate = self.draw_rate();
                }
                v_now = v_target.min(v_now + rate * dt);
            } else if v_target < v_now {
                if chasing >= 0 {
                    chasing = -1;
                    rate = self.draw_rate();
                }
                v_now = v_target.max(v_now - rate * dt);
            } else {
                chasing = 0;
            }
            let v = v_now.max(1e-6);
            let step = (v * dt)
                .min(total - s)
                .max(0.0)
                .min((self.finish_at_m - s).max(0.0));
            speeds.push(step);
            running.push(gait);
            match pool_mode {
                2 => {
                    // The pool climbs linearly to the decayed cap.
                    stamina = rest_cap * (1.0 - rest_left.max(0.0) / self.rest_sec);
                }
                1 => {
                    let drain = STAMINA_RUN_RATE
                        * if on_track { STAMINA_TRACK_COST } else { 1.0 };
                    stamina = (stamina - step * drain).max(0.0);
                    if stamina <= 0.0 && self.rest_sec > 0.0 {
                        resting = true;
                        rest_left = self.rest_sec;
                        rest_cap = stamina_cap * self.stamina_decay;
                    }
                }
                _ => {}
            }
            caps_hist.push(stamina_cap);
            stamina_hist.push(stamina);
            s += step;
            t += dt;
            if loiter_idx.is_some() {
                loiter_left -= dt;
                if loiter_left <= 0.0 || s >= total - 1e-9 {
                    loiter_idx = None;
                }
            } else if resting && rest_left <= 0.0 {
                // The rest is over: the cap steps down, the pool is full
                // again at the new mark, and the run picks back up.
                stamina_cap = rest_cap;
                stamina = rest_cap;
                resting = false;
            }
        }

        let (cadence, steps) = self.cadence_series(&speeds);
        SpeedPlan {
            speed: speeds,
            running,
            cadence,
            steps,
            stamina: stamina_hist,
            stamina_caps: caps_hist,
            stamina_max: self.stamina_max,
        }
    }

    /// Instantaneous cadence and cumulative integer steps per plan step.
    fn cadence_series(&mut self, speeds: &[f64]) -> (Vec<f64>, Vec<i64>) {
        let mut cadence: Vec<f64> = vec![];
        let mut steps: Vec<i64> = vec![];
        let mut total_steps = 0i64;
        let mut drift = self.rng.gauss(DRIFT_SIGMA_SPM);
        let mut rest = 0.0;
        for &v in speeds {
            let v_per_s = v / DT_SEC;
            if v_per_s < 0.15 {
                // Standing still: the counter keeps a faint residue of the
                // previous gait, sometimes nothing at all.
                if self.rng.random() < 0.16 {
                    cadence.push(0.0);
                    steps.push(total_steps);
                    continue;
                }
                let residue = (drift + self.rng.uniform(-6.0, 6.0)).max(0.0).min(CADENCE_MAX_SPM);
                cadence.push(residue);
                total_steps += (residue / 60.0 * DT_SEC + self.rng.random()) as i64;
                steps.push(total_steps);
                continue;
            }
            // `v` is metres per step; the stride table reads metres per
            // second, so the speed converts before the lookup.
            let target = 60.0 * v_per_s / stride_at(v_per_s, self.stride_scale).max(0.2);
            drift = DRIFT_PHI * drift
                + self.rng.gauss(DRIFT_SIGMA_SPM * (1.0 - DRIFT_PHI * DRIFT_PHI).sqrt());
            let value = target + drift;
            let value = value.max(CADENCE_MIN_SPM).min(CADENCE_MAX_SPM);
            cadence.push(value);
            // Per-step quantisation: carry the fractional step over 5 s.
            rest += value / 60.0 * DT_SEC;
            let whole = rest as i64;
            if whole > 0 {
                rest -= whole as f64;
            }
            total_steps += whole;
            steps.push(total_steps);
        }
        (cadence, steps)
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (b.0 - a.0).hypot(b.1 - a.1)
}

/// Stations where the pace schedule slows: real corners and marked spots.
///
/// A corner is where the path's heading changes at least CORNER_SLOW_DEG
/// over the lookback window. Forced spots slow unconditionally regardless
/// of heading (the map marks them as `crossing: "slow"` Points).
pub fn slow_stations_of(
    path_xy: &[(f64, f64)],
    forced_xy: &[(f64, f64)],
    lookback_m: f64,
) -> Vec<f64> {
    let center = crate::stroll::Centerline::new(path_xy.to_vec());
    let mut stations: Vec<f64> = forced_xy
        .iter()
        .map(|xy| round3(center.nearest_s(*xy)))
        .collect();
    if lookback_m > 0.0 && center.pts.len() >= 3 {
        for i in 1..center.pts.len().saturating_sub(1) {
            let here = center.pts_index_station(i);
            let lo = (here - lookback_m).max(0.0);
            let hi = center.total.min(here + lookback_m);
            let t1 = center.tangent_at_window(lo, TANGENT_WINDOW_M, &[]);
            let t2 = center.tangent_at_window(hi, TANGENT_WINDOW_M, &[]);
            let dot = (t1.0 * t2.0 + t1.1 * t2.1).clamp(-1.0, 1.0);
            if dot.acos().to_degrees() >= CORNER_SLOW_DEG {
                stations.push(round3(here));
            }
        }
    }
    stations.sort_by(|a, b| a.partial_cmp(b).unwrap());
    stations.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    stations
}

/// Stations along the walk of the anchor points (checkpoints + start).
pub fn anchor_stations_of(path_xy: &[(f64, f64)], anchors_xy: &[(f64, f64)]) -> Vec<f64> {
    let center = crate::stroll::Centerline::new(path_xy.to_vec());
    let mut stations: Vec<f64> = anchors_xy
        .iter()
        .map(|a| round3(center.nearest_s(*a)))
        .collect();
    stations.sort_by(|a, b| a.partial_cmp(b).unwrap());
    stations.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    stations
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

use crate::stroll::TANGENT_WINDOW_M;

