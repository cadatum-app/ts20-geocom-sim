//! The simulated Leica TS20: state, physics and one handler per GeoCOM RPC.
//!
//! Where a real TS20 (Captivate 11.0) has been observed, replies follow it exactly: field
//! layout, number formatting, return codes and typical timing. Everything else follows the
//! Leica GeoCOM reference manual (TPS1200/Nova layouts). See `docs/FIDELITY.md`.
//!
//! The handler is pure with respect to time: the caller sets the clock with [`Instrument::tick`]
//! and receives how long the instrument is busy with each request ([`Outcome::busy`]).

use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use crate::frame::{Reply, Request, Value};
use crate::scene::{diff, norm, Dir, Rng, Scene, Walk};

// Return codes (Leica GeoCOM manual).
pub const GRC_OK: u32 = 0;
pub const GRC_IVPARAM: u32 = 2;
pub const GRC_IVRESULT: u32 = 3;
pub const GRC_TIME_OUT: u32 = 6;
pub const GRC_NOTOK: u32 = 26;
pub const GRC_COM_PROC_UNAVAIL: u32 = 3081;
/// CSV_CheckProperty property number for the optional GeoCOM authentication licence (property 44).
/// A standard TS20/TS16 ships with it absent (`5139:44` → 0), so clients skip the 5105/5106
/// handshake (docs/FIDELITY.md). Add 44 to `Config::licences` to simulate an auth-licensed instrument.
pub const CSV_PROPERTY_AUTHENTICATION: i64 = 44;
pub const GRC_TMC_ACCURACY_GUARANTEE: u32 = 1284;
pub const GRC_TMC_ANGLE_OK: u32 = 1285;
pub const GRC_TMC_BUSY: u32 = 1293;
pub const GRC_MOT_NOT_OCONST: u32 = 1794;
pub const GRC_MOT_NOT_CONFIG: u32 = 1795;
pub const GRC_AUT_NO_TARGET: u32 = 8710;
pub const GRC_AUT_NOT_ENABLED: u32 = 8714;
pub const GRC_AUT_NO_WORKING_AREA: u32 = 8720;
pub const GRC_AUT_NO_LOCK: u32 = 8725;

/// ATR field of view, half angle (rad). About 0.75 gon.
pub const ATR_HALF_FOV: f64 = 0.012;
/// ATR aim range to a prism (m).
pub const ATR_RANGE: f64 = 1000.0;
/// Reflectorless range (m).
pub const RL_RANGE: f64 = 1000.0;
/// Prism EDM range (m).
pub const PRISM_RANGE: f64 = 3500.0;
/// The EDM beam still returns from a prism this far off the line of sight (m).
pub const BEAM_TOLERANCE: f64 = 0.10;
/// Lock keeps predicting the prism's path for this long after losing sight of it (s). A TS20
/// reported 2 (prediction) for about 1.2 to 1.9 s before 0.
pub const LOCK_PREDICTION: f64 = 1.5;
/// While locked, a prism moving across the line of sight faster than this (rad/s) starts to give
/// distances with RC 1284; above `ACCURACY_RATE_ALL` every distance has it.
pub const ACCURACY_RATE: f64 = 0.05;
pub const ACCURACY_RATE_ALL: f64 = 0.12;
/// PowerSearch rotation speed (rad/s): one full turn takes about 7 s, as observed on a TS20.
pub const PS_SPEED: f64 = 1.0;
/// Default PowerSearch range (m).
pub const PS_DEFAULT_MAX: f64 = 300.0;
/// Highest speed accepted by MOT_SetVelocity (rad/s).
pub const MOT_MAX_SPEED: f64 = 0.79;

/// Instrument identity and start-up choices.
#[derive(Debug, Clone)]
pub struct Config {
    /// CSV_GetInstrumentName.
    pub name: String,
    /// CSV_GetInstrumentNo.
    pub serial: i64,
    /// CSV_GetSWVersion: release, version, subversion.
    pub firmware: (i64, i64, i64),
    /// CSV_GetDeviceConfig: precision class and configuration type, as reported by a TS20.
    pub device_class: i64,
    pub device_type: i64,
    /// CSV_GetReflectorlessClass.
    pub refless_class: i64,
    /// CSV_CheckProperty: licence properties reported as installed.
    pub licences: Vec<i64>,
    pub seed: u64,
    /// Battery charge at power-on (%).
    pub battery: f64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            name: "TS20".into(),
            serial: 1_000_000,
            firmware: (11, 0, 0),
            device_class: 950,
            device_type: 3742,
            refless_class: 4,
            licences: vec![25],
            seed: 1,
            battery: 100.0,
        }
    }
}

/// The result of one request.
#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub reply: Reply,
    /// How long the instrument works on it before replying (s), on top of link latency.
    pub busy: f64,
}

impl Outcome {
    fn ok(values: Vec<Value>) -> Self {
        Self { reply: Reply::ok(values), busy: 0.0 }
    }
    fn rc(rc: u32, values: Vec<Value>) -> Self {
        Self { reply: Reply::rc(rc, values), busy: 0.0 }
    }
    fn after(mut self, busy: f64) -> Self {
        self.busy = busy;
        self
    }
}

fn ok() -> Outcome {
    Outcome::ok(vec![])
}
fn bad() -> Outcome {
    Outcome::rc(GRC_IVPARAM, vec![])
}

/// Motor controller state (MOT_StartController / MOT_StopController).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Motor {
    Idle,
    /// Velocity mode (MOT_OCONST), with the speeds last set (rad/s).
    Velocity {
        hz: f64,
        v: f64,
    },
}

/// ATR lock state, as MOT_ReadLockStatus reports it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Lock {
    Out,
    /// AUT_LockIn was accepted; the lock is reported from `ready` (a TS20 takes 0.3 to 4.3 s).
    Acquiring {
        ready: f64,
    },
    In,
    /// Sight lost at this time; the instrument predicts the path for a short while.
    Predicting {
        since: f64,
    },
}

/// Distance measurement state.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Dist {
    None,
    /// A single measurement: ready at `ready`, `sd` None if the EDM got no return.
    Single {
        ready: f64,
        hz: f64,
        v: f64,
        sd: Option<f64>,
        /// The prism moved too fast for a guaranteed accuracy (RC 1284).
        rough: bool,
    },
}

/// Prism types (BAP_PRISMTYPE) with the TS20's names and additive constants (m, relative to
/// the Leica round prism). Round and mini were observed on a real TS20; the rest follow Leica's
/// published constants and are marked as assumed in docs/FIDELITY.md.
const PRISMS: &[(i64, &str, f32, i64)] = &[
    (0, "Leica Circ Prism", 0.0, 1),
    (1, "Leica Mini Prism", 0.0175, 1),
    (2, "Leica Tape", 0.0344, 2),
    (3, "Leica 360 Prism", 0.0231, 1),
    (7, "Leica Mini 360", 0.030, 1),
    (8, "Leica Mini Zero", 0.0, 1),
    (10, "Leica Tape NDS", 0.0344, 2),
    (11, "Leica GRZ121", 0.0175, 1),
    (12, "Leica MPR122", 0.0280, 1),
];

/// User-defined prism (BAP_SetUserPrismDef).
#[derive(Debug, Clone)]
struct UserPrism {
    add_const: f64,
    refl_type: i64,
    creator: String,
}

pub struct Instrument {
    pub cfg: Config,
    pub scene: Scene,
    rng: Rng,
    /// Simulation time (s since power-on).
    pub t: f64,
    uptime_ms0: u64,
    pub powered: bool,

    // Telescope: physical line of sight, and which face is in use.
    pub aim: Dir,
    pub face2: bool,
    /// World azimuth of the horizontal circle's zero.
    ori: f64,
    pub motor: Motor,
    incline: (f64, f64),

    // Station and corrections.
    station: [f64; 4],
    refl_height: f64,
    incline_switch: i64,
    ang_switch: [i64; 4],
    atm: [f64; 4],
    atm_ppm_override: Option<f64>,
    geo_ppm: [f64; 5],
    refraction: (i64, f64, f64),
    refraction_method: i64,

    // EDM and targets.
    pub edm_mode: i64,
    pub target_type: i64,
    pub prism_type: i64,
    prism_name: String,
    prism_const: f64,
    user_prisms: BTreeMap<String, UserPrism>,
    meas_prg: i64,
    dist: Dist,
    /// When the last continuous-mode (EDM mode 6 to 9) measurement finished: the EDM answers
    /// quickly while it keeps running, and needs about 0.5 s to start again.
    edm_warm: f64,
    pub tracking: bool,
    pub laser: bool,
    egl_intensity: i64,
    trk_light: (i64, i64),
    boomerang: i64,
    laserlot: (i64, i64),

    // Automation.
    pub user_atr: bool,
    pub user_lock: bool,
    pub lock: Lock,
    fine_adjust_mode: i64,
    lock_fly: i64,
    atr_tol: (f64, f64),
    aut_timeout: (f64, f64),
    search_area: ([f64; 4], bool),
    user_spiral: (f64, f64),
    ps_range: (f64, f64, bool),
    atr_setting: (i64, i64, i64),

    // System.
    pub battery: f64,
    pub precision: u32,
    user_name: String,
    clock_offset: f64,
    misc: BTreeMap<u32, Vec<Value>>,
    /// Requests answered since power-on, by RPC.
    pub counts: BTreeMap<u32, u64>,
}

impl Instrument {
    pub fn new(cfg: Config, scene: Scene) -> Self {
        let mut rng = Rng::new(cfg.seed);
        let uptime_ms0 = 3_000_000 + (rng.uniform() * 2_000_000.0) as u64;
        let ori = rng.uniform() * TAU;
        let incline = (rng.gauss() * 4e-5, rng.gauss() * 4e-5);
        let battery = cfg.battery;
        let mut s = Self {
            cfg,
            scene,
            rng,
            t: 0.0,
            uptime_ms0,
            powered: true,
            aim: Dir { az: 0.0, zen: FRAC_PI_2 },
            face2: false,
            ori,
            motor: Motor::Idle,
            incline,
            station: [0.0, 0.0, 0.0, 0.0],
            refl_height: 0.0,
            incline_switch: 1,
            ang_switch: [1, 1, 1, 1],
            atm: [0.000000658, 1013.25, 12.0, 7.5],
            atm_ppm_override: None,
            geo_ppm: [0.0, 1.0, 0.0, 0.0, 0.0],
            refraction: (1, 6_378_000.0, 0.13),
            refraction_method: 1,
            edm_mode: 2,
            target_type: 0,
            prism_type: 0,
            prism_name: String::new(),
            prism_const: 0.0,
            user_prisms: BTreeMap::new(),
            meas_prg: 0,
            dist: Dist::None,
            edm_warm: f64::NEG_INFINITY,
            tracking: false,
            laser: false,
            egl_intensity: 0,
            trk_light: (0, 1),
            boomerang: 0,
            laserlot: (0, 2),
            user_atr: false,
            user_lock: false,
            lock: Lock::Out,
            fine_adjust_mode: 0,
            lock_fly: 0,
            atr_tol: (0.000157, 0.000157),
            aut_timeout: (40.0, 40.0),
            search_area: ([0.0, FRAC_PI_2, 0.4, 0.3], false),
            user_spiral: (0.1, 0.1),
            ps_range: (0.0, PS_DEFAULT_MAX, false),
            atr_setting: (0, 0, 0),
            battery,
            precision: 15,
            user_name: String::new(),
            clock_offset: 0.0,
            misc: BTreeMap::new(),
            counts: BTreeMap::new(),
        };
        s.set_prism_type(0);
        s.aim.az = norm(s.ori + 0.3);
        s
    }

    /// Switches the instrument off (COM_SwitchOffTPS, or the console). It stops answering.
    pub fn power_off(&mut self) {
        self.powered = false;
        self.motor = Motor::Idle;
        self.lock = Lock::Out;
        self.tracking = false;
        self.laser = false;
    }

    /// Powers on again: settings that do not survive a restart return to their defaults.
    pub fn power_on(&mut self) {
        if self.powered {
            return;
        }
        let (cfg, scene, t, battery) = (self.cfg.clone(), self.scene.clone(), self.t, self.battery);
        let seed = self.rng.next_u64();
        *self = Instrument::new(Config { seed, ..cfg }, scene);
        self.cfg.seed = seed;
        self.t = t;
        self.battery = battery;
    }

    // ---- time ---------------------------------------------------------------------------

    /// Advances the simulation to time `t` (s): motors, lock following, battery.
    pub fn tick(&mut self, t: f64) {
        let dt = t - self.t;
        if dt <= 0.0 {
            return;
        }
        if let Motor::Velocity { hz, v } = self.motor {
            let sign = if self.face2 { -1.0 } else { 1.0 };
            self.aim.az = norm(self.aim.az + hz * dt);
            self.aim.zen = (self.aim.zen + sign * v * dt).clamp(0.01, PI - 0.01);
        }
        self.t = t;
        if let Lock::Acquiring { ready } = self.lock {
            if t >= ready {
                // The instrument follows the prism while it locks in.
                self.lock = if self.atr_sees_prism_anywhere().is_some() { Lock::In } else { Lock::Out };
            }
        }
        match self.lock {
            Lock::In | Lock::Predicting { .. } => match self.atr_sees_prism_anywhere() {
                Some((d, _)) => {
                    self.aim = d;
                    self.lock = Lock::In;
                }
                None => {
                    if let Lock::Predicting { since } = self.lock {
                        if t - since > LOCK_PREDICTION {
                            self.lock = Lock::Out;
                        }
                    } else {
                        // Sight was last confirmed at the previous tick.
                        self.lock = Lock::Predicting { since: t - dt };
                    }
                }
            },
            Lock::Out | Lock::Acquiring { .. } => {}
        }
        self.battery = (self.battery - dt / 300.0).max(0.0);
    }

    fn uptime_ms(&self) -> i64 {
        self.uptime_ms0 as i64 + (self.t * 1000.0) as i64
    }

    // ---- angles -------------------------------------------------------------------------

    fn hz_of(&self, d: Dir) -> f64 {
        if self.face2 {
            norm(d.az - self.ori + PI)
        } else {
            norm(d.az - self.ori)
        }
    }

    fn v_of(&self, d: Dir) -> f64 {
        if self.face2 {
            TAU - d.zen
        } else {
            d.zen
        }
    }

    /// Current Hz and V readings, with the instrument's small reading noise.
    pub fn readings(&mut self) -> (f64, f64) {
        let n = 2e-7;
        let hz = norm(self.hz_of(self.aim) + self.rng.gauss() * n);
        let v = self.v_of(self.aim) + self.rng.gauss() * n;
        (hz, v)
    }

    /// The physical direction for Hz/V readings; V decides the face.
    fn dir_from_readings(&self, hz: f64, v: f64) -> Option<(Dir, bool)> {
        let v = v.rem_euclid(TAU);
        if !(0.0..TAU).contains(&v) || v == 0.0 || v == PI {
            return None;
        }
        if v < PI {
            Some((Dir { az: norm(hz + self.ori), zen: v }, false))
        } else {
            Some((Dir { az: norm(hz + self.ori - PI), zen: TAU - v }, true))
        }
    }

    /// Time to turn the telescope between two directions (s).
    fn turn_time(from: Dir, to: Dir) -> f64 {
        0.4 + diff(to.az, from.az).abs().max((to.zen - from.zen).abs()) / 2.0
    }

    /// Time for AUT_FineAdjust to centre on a prism `off` rad from the line of sight. Observed on
    /// a TS20 with a 20° x 10° window: 1.5 to 1.6 s when the prism is close, 2.5 to 3.6 s a little
    /// further, 7 to 11 s after a search that ended far off.
    fn fine_adjust_time(&mut self, off: f64) -> f64 {
        1.45 + 0.15 * self.rng.uniform() + 27.0 * (off - ATR_HALF_FOV / 4.0).max(0.0)
    }

    /// Leaves the telescope near the prism as it will be `busy` seconds from now, when a search
    /// ends: within a few mrad, so a fine adjust (or lock-in) still finds it in the ATR field of
    /// view.
    fn coarse_aim(&mut self, busy: f64) {
        let (d, _) = self.scene.prism_polar(self.t + busy);
        let e = 0.003;
        self.aim = Dir { az: norm(d.az + self.rng.gauss() * e), zen: d.zen + self.rng.gauss() * e / 2.0 };
    }

    /// Centres on the prism as it will be `busy` seconds from now, when an ATR action ends.
    fn atr_aim_after(&mut self, busy: f64) {
        let (d, _) = self.scene.prism_polar(self.t + busy);
        self.atr_aim(d);
    }

    // ---- ATR ------------------------------------------------------------------------------

    /// Prism direction and slope distance, if ATR could see it at all (prism mode, visible,
    /// in range).
    fn atr_sees_prism_anywhere(&self) -> Option<(Dir, f64)> {
        if self.target_type != 0 || !self.scene.visible(self.t) {
            return None;
        }
        let (d, sd) = self.scene.prism_polar(self.t);
        (sd <= ATR_RANGE && sd > 1.5).then_some((d, sd))
    }

    /// Prism direction if it lies within `half` (rad) of the current aim.
    fn atr_find(&self, half_hz: f64, half_v: f64) -> Option<Dir> {
        let (d, _) = self.atr_sees_prism_anywhere()?;
        let dhz = diff(d.az, self.aim.az).abs() * self.aim.zen.sin().max(0.05);
        let dv = (d.zen - self.aim.zen).abs();
        (dhz <= half_hz && dv <= half_v).then_some(d)
    }

    /// Aims at the prism with ATR's residual error (about 1").
    fn atr_aim(&mut self, d: Dir) {
        let e = 1e-6;
        self.aim = Dir { az: norm(d.az + self.rng.gauss() * e), zen: d.zen + self.rng.gauss() * e };
    }

    // ---- EDM ------------------------------------------------------------------------------

    /// True in the continuous EDM modes (EDM_CONT_*: 6 to 9).
    fn edm_continuous(&self) -> bool {
        matches!(self.edm_mode, 6..=9)
    }

    /// Seconds for one EDM measurement in the current mode; `sd` None when nothing returns.
    /// Observed on a TS20: prism, mode 2, about 0.95 s; reflectorless 1.05 to 2.3 s; no return
    /// from a prism about 0.65 s; continuous mode 6, 0.45 to 0.55 s for the first distance and
    /// 20 to 90 ms for each one after it.
    fn edm_time(&mut self, sd: Option<f64>) -> f64 {
        let u = self.rng.uniform();
        if self.edm_continuous() {
            return if self.t - self.edm_warm < 2.0 { 0.02 + 0.07 * u } else { 0.42 + 0.14 * u };
        }
        let Some(sd) = sd else {
            return if self.target_type == 0 { 0.6 + 0.1 * u } else { 1.0 + 0.3 * u };
        };
        let base = match self.edm_mode {
            3 => 0.6,
            4 | 12 | 13 | 14 => 2.4,
            10 | 11 => 3.0,
            _ if self.target_type == 1 => 1.05 + 0.4 * u,
            _ => 0.93 + 0.06 * u,
        };
        base + sd / 1000.0
    }

    /// Angular speed of the prism across the line of sight (rad/s).
    fn prism_rate(&self) -> f64 {
        let (d1, _) = self.scene.prism_polar(self.t);
        let (d0, _) = self.scene.prism_polar(self.t - 0.5);
        d1.angle_to(d0) / 0.5
    }

    /// Measures a slope distance along the current line of sight, or None if nothing returns.
    fn measure_sd(&mut self) -> Option<f64> {
        if self.target_type == 0 {
            if self.lock == Lock::In || self.user_atr {
                if let Some(d) = self.atr_find(ATR_HALF_FOV, ATR_HALF_FOV) {
                    self.atr_aim(d);
                }
            }
            if !self.scene.visible(self.t) {
                return None;
            }
            let (d, sd) = self.scene.prism_polar(self.t);
            if sd > PRISM_RANGE || self.aim.angle_to(d) * sd > BEAM_TOLERANCE {
                return None;
            }
            Some(sd + self.rng.gauss() * (0.0008 + 1e-6 * sd))
        } else {
            let sd = self.scene.reflectorless_hit(self.aim).filter(|&s| s <= RL_RANGE && s > 0.3)?;
            Some(sd + self.rng.gauss() * (0.0015 + 2e-6 * sd))
        }
    }

    /// Starts a single measurement now.
    fn start_single(&mut self) -> f64 {
        let sd = self.measure_sd();
        let (hz, v) = self.readings();
        let ready = self.t + self.edm_time(sd);
        if self.edm_continuous() {
            self.edm_warm = ready;
        }
        // Observed only while locked: a quickly moving prism gives RC 1284 with the values.
        let rough = sd.is_some() && self.lock == Lock::In && {
            let p = ((self.prism_rate() - ACCURACY_RATE) / (ACCURACY_RATE_ALL - ACCURACY_RATE)).clamp(0.0, 1.0);
            self.rng.uniform() < p
        };
        self.dist = Dist::Single { ready, hz, v, sd, rough };
        ready - self.t
    }

    /// The latest distance for GetSimpleMea-style calls: `(rc, hz, v, sd, busy)`.
    fn latest(&mut self, wait_ms: Option<i64>) -> (u32, f64, f64, f64, f64) {
        if self.tracking {
            let sd = self.measure_sd();
            let (hz, v) = self.readings();
            return match sd {
                Some(sd) => (GRC_OK, hz, v, sd, 0.12),
                None => (GRC_TMC_ANGLE_OK, hz, v, 0.0, 0.12),
            };
        }
        match self.dist {
            Dist::None => {
                let (hz, v) = self.readings();
                (GRC_TMC_ANGLE_OK, hz, v, 0.0, 0.0)
            }
            Dist::Single { ready, hz, v, sd, rough } => {
                let remaining = (ready - self.t).max(0.0);
                let wait = wait_ms.unwrap_or(0).max(0) as f64 / 1000.0;
                if remaining > wait {
                    return (GRC_TMC_BUSY, hz, v, 0.0, wait);
                }
                match sd {
                    Some(sd) if rough => (GRC_TMC_ACCURACY_GUARANTEE, hz, v, sd, remaining),
                    Some(sd) => (GRC_OK, hz, v, sd, remaining),
                    None => (GRC_TMC_ANGLE_OK, hz, v, 0.0, remaining),
                }
            }
        }
    }

    /// Coordinates of the target from Hz, V and slope distance (station, orientation and
    /// reflector height applied).
    fn coords(&self, hz: f64, v: f64, sd: f64) -> [f64; 3] {
        let (hz1, zen) = if v > PI { (norm(hz - PI), TAU - v) } else { (hz, v) };
        let hd = sd * zen.sin();
        let [e0, n0, h0, hi] = self.station;
        [e0 + hd * hz1.sin(), n0 + hd * hz1.cos(), h0 + hi + sd * zen.cos() - self.refl_height]
    }

    fn atm_ppm(&self) -> f64 {
        self.atm_ppm_override.unwrap_or_else(|| {
            let [_, p, t, _] = self.atm;
            282.2 - 0.29065 * p / (1.0 + 0.003661 * t)
        })
    }

    fn set_prism_type(&mut self, t: i64) -> bool {
        if let Some(&(_, name, c, _)) = PRISMS.iter().find(|p| p.0 == t) {
            self.prism_type = t;
            self.prism_name = name.into();
            self.prism_const = f64::from(c);
            true
        } else if matches!(t, 4 | 5 | 6 | 9) {
            self.prism_type = t;
            true
        } else {
            false
        }
    }

    fn incline_values(&mut self) -> (f64, f64) {
        (self.incline.0 + self.rng.gauss() * 5e-7, self.incline.1 + self.rng.gauss() * 5e-7)
    }

    // ---- dispatch -------------------------------------------------------------------------

    /// Answers one request. The caller must have called [`Instrument::tick`] first.
    pub fn handle(&mut self, req: &Request) -> Outcome {
        let out = self.dispatch(req);
        if out.reply.rc_com == 0 {
            *self.counts.entry(req.rpc).or_default() += 1;
        }
        out
    }

    fn dispatch(&mut self, r: &Request) -> Outcome {
        match r.rpc {
            // ---- COM ----
            0 => ok(),
            1 => ok(),
            107 => match r.i64(0) {
                Some(n @ 0..=15) => {
                    self.precision = n as u32;
                    ok()
                }
                _ => bad(),
            },
            108 => Outcome::ok(vec![i64::from(self.precision).into()]),
            109 | 115 => ok(),
            110 => Outcome::ok(vec![3i64.into(), 50i64.into(), 0i64.into()]),
            111 => ok(),
            112 => {
                // Replies first, then switches off (the server handles the power state).
                self.misc.insert(112, vec![]);
                ok()
            }
            113 => Outcome::ok(vec![false.into()]),
            114 => ok(),

            // ---- EDM ----
            1004 => match r.i64(0) {
                Some(on @ 0..=1) => {
                    self.laser = on == 1;
                    ok()
                }
                _ => bad(),
            },
            1007 | 1061 => self.set_long(r, |s, v| s.boomerang = v),
            1044 => Outcome::ok(vec![self.boomerang.into()]),
            1010 => ok(),
            1031 => self.set_long(r, |s, v| s.trk_light.0 = v),
            1032 => self.set_long(r, |s, v| s.trk_light.1 = v),
            1040 => Outcome::ok(vec![self.trk_light.0.into()]),
            1041 => Outcome::ok(vec![self.trk_light.1.into()]),
            1058 => Outcome::ok(vec![self.egl_intensity.into()]),
            1059 => match r.i64(0) {
                Some(v @ 0..=3) => {
                    self.egl_intensity = v;
                    ok()
                }
                _ => bad(),
            },
            1070 => Outcome::ok(vec![self.tracking.into()]),

            // ---- TMC ----
            2003 => {
                let (hz, v) = self.readings();
                let (c, l) = self.incline_values();
                let ms = self.uptime_ms();
                Outcome::ok(vec![
                    hz.into(),
                    v.into(),
                    f64::from(1.1920929e-7f32).into(),
                    ms.into(),
                    c.into(),
                    l.into(),
                    0.000003141592654.into(),
                    (ms - 7).into(),
                    i64::from(self.face2).into(),
                ])
            }
            2107 => {
                let (hz, v) = self.readings();
                Outcome::ok(vec![hz.into(), v.into()])
            }
            2026 => Outcome::ok(vec![i64::from(self.face2).into()]),
            2006 => match r.i64(0) {
                Some(v @ 0..=2) => {
                    self.incline_switch = v;
                    ok()
                }
                _ => bad(),
            },
            2007 => Outcome::ok(vec![self.incline_switch.into()]),
            2014 => Outcome::ok(self.ang_switch.iter().map(|&v| v.into()).collect()),
            2016 => {
                let v: Option<Vec<i64>> = (0..4).map(|i| r.i64(i)).collect();
                match v {
                    Some(v) => {
                        self.ang_switch.copy_from_slice(&v);
                        ok()
                    }
                    None => bad(),
                }
            }
            2008 => self.do_measure(r),
            2108 => {
                let (rc, hz, v, sd, busy) = self.latest(r.i64(0));
                if rc == GRC_TMC_BUSY {
                    // A TS20 answers a wait that ends before the distance with RC 6 and zeros.
                    return Outcome::rc(GRC_TIME_OUT, vec![0i64.into(), 0i64.into(), 0i64.into()]).after(busy);
                }
                Outcome::rc(rc, vec![hz.into(), v.into(), sd.into()]).after(busy)
            }
            2117 => {
                if !self.tracking {
                    self.tracking = true;
                }
                let (rc, hz, v, sd, _) = self.latest(None);
                Outcome::rc(rc, vec![hz.into(), v.into(), sd.into()]).after(0.3)
            }
            2167 => {
                let (rc, hz, v, sd, busy) = self.latest(r.i64(0));
                let (c, l) = self.incline_values();
                let dist_time = (self.uptime_ms() as f64).into();
                Outcome::rc(
                    rc,
                    vec![
                        hz.into(),
                        v.into(),
                        f64::from(1.1920929e-7f32).into(),
                        c.into(),
                        l.into(),
                        0.000003141592654.into(),
                        sd.into(),
                        dist_time,
                    ],
                )
                .after(busy)
            }
            2082 => {
                let (rc, hz, v, sd, busy) = self.latest(r.i64(0));
                let ms = self.uptime_ms();
                let [e, n, h] = if sd > 0.0 { self.coords(hz, v, sd) } else { [0.0; 3] };
                let cont = if self.tracking && sd > 0.0 { [e, n, h] } else { [0.0; 3] };
                let rc = if sd > 0.0 { GRC_OK } else { rc };
                Outcome::rc(
                    rc,
                    vec![
                        e.into(),
                        n.into(),
                        h.into(),
                        ms.into(),
                        cont[0].into(),
                        cont[1].into(),
                        cont[2].into(),
                        if self.tracking { ms.into() } else { 0i64.into() },
                    ],
                )
                .after(busy)
            }
            2116 => {
                let (rc, hz, v, sd, busy) = self.latest(r.i64(0));
                let [e, n, h] = if sd > 0.0 { self.coords(hz, v, sd) } else { [0.0; 3] };
                Outcome::rc(rc, vec![e.into(), n.into(), h.into()]).after(busy)
            }
            2022 => {
                let sd = self.measure_sd();
                let level = sd.map_or(0.0, |sd| (95.0 - sd / 20.0).max(5.0) + self.rng.gauss());
                let ms = self.uptime_ms();
                Outcome::rc(if sd.is_some() { GRC_OK } else { 1294 }, vec![level.into(), ms.into()]).after(0.5)
            }
            2009 => Outcome::ok(self.station.iter().map(|&v| v.into()).collect()),
            2010 => match (r.f64(0), r.f64(1), r.f64(2), r.f64(3)) {
                (Some(e), Some(n), Some(h), Some(hi)) => {
                    self.station = [e, n, h, hi];
                    ok()
                }
                _ => bad(),
            },
            2011 => Outcome::ok(vec![self.refl_height.into()]),
            2012 => match r.f64(0) {
                Some(h) => {
                    self.refl_height = h;
                    ok()
                }
                None => bad(),
            },
            2113 => match r.f64(0) {
                Some(hz) => {
                    let face = if self.face2 { PI } else { 0.0 };
                    self.ori = norm(self.aim.az + face - hz);
                    ok()
                }
                None => bad(),
            },
            2019 => match (r.f64(0), r.f64(1)) {
                (Some(sd), Some(_)) if sd > 0.0 => {
                    let (hz, v) = self.readings();
                    self.dist = Dist::Single { ready: self.t, hz, v, sd: Some(sd), rough: false };
                    self.tracking = false;
                    ok()
                }
                _ => bad(),
            },
            2020 => match r.i64(0) {
                Some(m @ 0..=14) => {
                    self.edm_mode = m;
                    ok()
                }
                _ => bad(),
            },
            2021 => Outcome::ok(vec![self.edm_mode.into()]),
            2023 => Outcome::ok(vec![if self.target_type == 0 { self.prism_const } else { 0.0 }.into()]),
            2024 => match r.f64(0) {
                Some(c) if c.abs() < 1.0 => {
                    self.prism_const = c;
                    ok()
                }
                _ => bad(),
            },
            2028 => match (r.f64(0), r.f64(1), r.f64(2), r.f64(3)) {
                (Some(l), Some(p), Some(t), Some(w)) if p > 0.0 => {
                    self.atm = [l, p, t, w];
                    self.atm_ppm_override = None;
                    ok()
                }
                _ => bad(),
            },
            2029 => Outcome::ok(self.atm.iter().map(|&v| v.into()).collect()),
            2030 => match (r.i64(0), r.f64(1), r.f64(2)) {
                (Some(on), Some(rad), Some(k)) => {
                    self.refraction = (on, rad, k);
                    ok()
                }
                _ => bad(),
            },
            2031 => Outcome::ok(vec![self.refraction.0.into(), self.refraction.1.into(), self.refraction.2.into()]),
            2090 => self.set_long(r, |s, v| s.refraction_method = v),
            2091 => Outcome::ok(vec![self.refraction_method.into()]),
            2114 | 2115 => Outcome::ok(vec![0i64.into()]),
            2126 => {
                let ppm = self.atm_ppm() + self.geo_ppm[4];
                let pc = if self.target_type == 0 { self.prism_const } else { 0.0 };
                Outcome::ok(vec![ppm.into(), pc.into()])
            }
            2148 => match r.f64(0) {
                Some(p) => {
                    self.atm_ppm_override = Some(p);
                    ok()
                }
                None => bad(),
            },
            2151 => Outcome::ok(vec![self.atm_ppm().into()]),
            2153 => {
                let v: Option<Vec<f64>> = (0..5).map(|i| r.f64(i)).collect();
                match v {
                    Some(v) => {
                        self.geo_ppm.copy_from_slice(&v);
                        ok()
                    }
                    None => bad(),
                }
            }
            2154 => {
                let g = self.geo_ppm;
                Outcome::ok(vec![(g[0] as i64).into(), g[1].into(), g[2].into(), g[3].into(), g[4].into()])
            }

            // ---- CSV ----
            5003 => Outcome::ok(vec![self.cfg.serial.into()]),
            5004 => Outcome::ok(vec![self.cfg.name.clone().into()]),
            5005 => match r.string(0) {
                Some(n) => {
                    self.user_name = n;
                    ok()
                }
                None => bad(),
            },
            5006 => Outcome::ok(vec![self.user_name.clone().into()]),
            5007 => self.set_datetime(r),
            5008 => {
                let [y, mo, d, h, mi, s, _] = self.datetime();
                Outcome::ok(vec![
                    y.into(),
                    Value::Byte(mo as u8),
                    Value::Byte(d as u8),
                    Value::Byte(h as u8),
                    Value::Byte(mi as u8),
                    Value::Byte(s as u8),
                ])
            }
            5117 => Outcome::ok(self.datetime().iter().map(|&v| v.into()).collect()),
            5009 => Outcome::ok(vec![(6.8 + 1.6 * self.battery / 100.0).into()]),
            5010 => Outcome::ok(vec![3.0.into()]),
            5011 => Outcome::ok(vec![24i64.into()]),
            5165 => Outcome::ok(vec![((6.8 + 1.6 * self.battery / 100.0) * 1000.0).round().into()]),
            5034 => {
                let (a, b, c) = self.cfg.firmware;
                Outcome::ok(vec![a.into(), b.into(), c.into()])
            }
            5035 => Outcome::ok(vec![self.cfg.device_class.into(), self.cfg.device_type.into()]),
            // Observed on a TS20: capacity %, then 2 and 1.
            5039 => Outcome::ok(vec![(self.battery.round() as i64).into(), 2i64.into(), 1i64.into()]),
            5040 => self.set_long(r, |s, v| s.laserlot.1 = v),
            5041 => Outcome::ok(vec![self.laserlot.1.into()]),
            5042 => Outcome::ok(vec![self.laserlot.0.into()]),
            5043 => self.set_long(r, |s, v| s.laserlot.0 = v),
            5100 => Outcome::ok(vec![self.cfg.refless_class.into()]),
            5139 => match r.i64(0) {
                Some(p) => Outcome::ok(vec![self.cfg.licences.contains(&p).into()]),
                None => bad(),
            },
            5155 | 5161 | 5163 => self.store(r),
            5156 | 5162 => Outcome::ok(vec![self.stored(r.rpc - 1).unwrap_or(0).into()]),
            // 5105 / 5106 — optional GeoCOM authentication challenge/response pair.
            // Wire shape (docs/FIDELITY.md): 5105 → 0,<signed 32-bit challenge> and
            // 5106 "<base64>",<same int> → 0. A client sends them only when the instrument
            // reports the GeoCOM authentication licence installed (CSV_CheckProperty 44); a
            // standard TS20/TS16 has it off, so clients skip the pair. The sim mirrors that
            // coupling: it completes the challenge/response only when licence 44 is configured,
            // and otherwise refuses like an unlicensed instrument (explicit COM_PROC_UNAVAIL).
            5105 => {
                if self.cfg.licences.contains(&CSV_PROPERTY_AUTHENTICATION) {
                    // Challenge: a signed 32-bit integer. Challenge/response values are not
                    // validated (the real instrument's validation algorithm is unknown).
                    let challenge = self.rng.next_u64() as i32 as i64;
                    Outcome::ok(vec![challenge.into()])
                } else {
                    Outcome { reply: Reply::com_error(GRC_COM_PROC_UNAVAIL), busy: 0.0 }
                }
            }
            5106 => {
                if self.cfg.licences.contains(&CSV_PROPERTY_AUTHENTICATION) {
                    ok()
                } else {
                    Outcome { reply: Reply::com_error(GRC_COM_PROC_UNAVAIL), busy: 0.0 }
                }
            }
            // Undocumented; a TS20 answers it with three empty strings and 0.
            5249 => Outcome::ok(vec!["".into(), "".into(), "".into(), 0i64.into()]),
            // Undocumented; a TS20 with nothing attached answers RC 26 and 0 after about 1 s.
            5245 => Outcome::rc(GRC_NOTOK, vec![0i64.into()]).after(1.03),

            // ---- MOT ----
            6001 => match r.i64(0) {
                Some(1) => {
                    self.motor = Motor::Velocity { hz: 0.0, v: 0.0 };
                    self.lock = Lock::Out;
                    ok()
                }
                Some(0 | 2..=7) => ok(),
                _ => bad(),
            },
            6002 => match r.i64(0) {
                Some(0 | 1) | None => {
                    self.motor = Motor::Idle;
                    ok()
                }
                _ => bad(),
            },
            6004 => match (r.f64(0), r.f64(1)) {
                (Some(hz), Some(v)) if hz.abs() <= MOT_MAX_SPEED && v.abs() <= MOT_MAX_SPEED => match self.motor {
                    Motor::Velocity { .. } => {
                        self.motor = Motor::Velocity { hz, v };
                        ok()
                    }
                    Motor::Idle => Outcome::rc(GRC_MOT_NOT_OCONST, vec![]),
                },
                _ => bad(),
            },
            6021 => Outcome::ok(vec![match self.lock {
                Lock::Out | Lock::Acquiring { .. } => 0i64,
                Lock::In => 1,
                Lock::Predicting { .. } => 2,
            }
            .into()]),

            // ---- AUT ----
            9007 => match (r.f64(0), r.f64(1)) {
                (Some(a), Some(b)) if a > 0.0 && b > 0.0 => {
                    self.atr_tol = (a, b);
                    ok()
                }
                _ => bad(),
            },
            9008 => Outcome::ok(vec![self.atr_tol.0.into(), self.atr_tol.1.into()]),
            9011 => match (r.f64(0), r.f64(1)) {
                (Some(a), Some(b)) if a > 0.0 && b > 0.0 => {
                    self.aut_timeout = (a, b);
                    ok()
                }
                _ => bad(),
            },
            9012 => Outcome::ok(vec![self.aut_timeout.0.into(), self.aut_timeout.1.into()]),
            9013 => self.lock_in(),
            9018 | 18005 => match r.i64(0) {
                Some(on @ 0..=1) => {
                    self.user_atr = on == 1;
                    if !self.user_atr {
                        self.user_lock = false;
                        self.lock = Lock::Out;
                    }
                    ok()
                }
                _ => bad(),
            },
            9019 | 18006 => Outcome::ok(vec![self.user_atr.into()]),
            9020 | 18007 => match r.i64(0) {
                Some(on @ 0..=1) => {
                    self.user_lock = on == 1;
                    if !self.user_lock {
                        self.lock = Lock::Out;
                    }
                    ok()
                }
                _ => bad(),
            },
            9021 | 18008 => Outcome::ok(vec![self.user_lock.into()]),
            9027 => self.make_positioning(r),
            9028 => self.change_face(r),
            9029 => match (r.f64(0), r.f64(1)) {
                (Some(a), Some(b)) if a > 0.0 && b > 0.0 => self.search(a / 2.0, b / 2.0),
                _ => bad(),
            },
            17020 => {
                let (a, b) = self.user_spiral;
                self.search(a / 2.0, b / 2.0)
            }
            9030 => Outcome::ok(vec![self.fine_adjust_mode.into()]),
            9031 => match r.i64(0) {
                Some(m @ 0..=1) => {
                    self.fine_adjust_mode = m;
                    ok()
                }
                _ => bad(),
            },
            9037 => match (r.f64(0), r.f64(1)) {
                (Some(a), Some(b)) if a >= 0.0 && b >= 0.0 => self.fine_adjust(a.max(ATR_HALF_FOV), b.max(ATR_HALF_FOV)),
                _ => bad(),
            },
            9040 => Outcome::ok(vec![self.user_spiral.0.into(), self.user_spiral.1.into()]),
            9041 => match (r.f64(0), r.f64(1)) {
                (Some(a), Some(b)) if a > 0.0 && b > 0.0 => {
                    self.user_spiral = (a, b);
                    ok()
                }
                _ => bad(),
            },
            9042 => {
                let ([a, b, c, d], e) = self.search_area;
                Outcome::ok(vec![a.into(), b.into(), c.into(), d.into(), e.into()])
            }
            9043 => match (r.f64(0), r.f64(1), r.f64(2), r.f64(3), r.i64(4)) {
                (Some(a), Some(b), Some(c), Some(d), Some(e)) if c > 0.0 && d > 0.0 => {
                    self.search_area = ([a, b, c, d], e != 0);
                    ok()
                }
                _ => bad(),
            },
            9047 => match (r.i64(0), r.i64(1)) {
                (Some(a), Some(b)) if a >= 0 && b > a && b <= 400 => {
                    self.ps_range.0 = a as f64;
                    self.ps_range.1 = b as f64;
                    ok()
                }
                _ => bad(),
            },
            9048 => self.set_long(r, |s, v| s.ps_range.2 = v != 0),
            9051 => match r.i64(0) {
                Some(dir @ (-1 | 1)) => self.power_search(dir as f64),
                _ => bad(),
            },
            9052 => self.power_search_window(),
            9102 => Outcome::ok(vec![self.lock_fly.into()]),
            9103 => self.set_long(r, |s, v| s.lock_fly = v),
            // Undocumented; a TS20 accepts these with RC 0 (seen as 6043:1.0, 9067:4, 9129:0).
            6043 | 9067 | 9129 => ok(),

            // ---- SUP, BMM, IOS, KDM, CTL, WIR ----
            14001 => {
                let v = self.misc.get(&14002).cloned().unwrap_or(vec![0i64.into(), 1i64.into(), 900_000i64.into()]);
                Outcome::ok(v)
            }
            14002 => match (r.i64(0), r.i64(1), r.i64(2)) {
                (Some(a), Some(b), Some(c)) => {
                    self.misc.insert(14002, vec![a.into(), b.into(), c.into()]);
                    ok()
                }
                _ => bad(),
            },
            14003 | 14006 => ok(),
            11001..=11004 | 20000 | 20001 => ok(),
            23107 => self.store(r),
            23108 => Outcome::ok(vec![self.stored(23107).unwrap_or(1).into()]),
            12003 => Outcome::ok(vec![1i64.into(), 0i64.into()]),
            8011 => Outcome::ok(vec![self.stored(8012).unwrap_or(1).into()]),
            8012 => self.store(r),
            17003 => Outcome::ok(vec![0i64.into(), 0i64.into()]),
            23669 => ok(),

            // ---- BAP ----
            17008 => match r.i64(0) {
                Some(t) if self.set_prism_type(t) => ok(),
                _ => bad(),
            },
            17009 => {
                if self.target_type == 1 {
                    Outcome::rc(GRC_IVRESULT, vec![0i64.into()])
                } else {
                    Outcome::ok(vec![self.prism_type.into()])
                }
            }
            17030 => match (r.i64(0), r.string(1)) {
                (Some(t), Some(name)) => {
                    if matches!(t, 4 | 5 | 6 | 9) {
                        match self.user_prisms.get(&name) {
                            Some(u) => {
                                self.prism_type = t;
                                self.prism_name = name;
                                self.prism_const = u.add_const;
                                ok()
                            }
                            None => bad(),
                        }
                    } else if self.set_prism_type(t) {
                        ok()
                    } else {
                        bad()
                    }
                }
                _ => bad(),
            },
            // In reflectorless mode a TS20 answers RC 3 with prism 0 and an empty name.
            17031 => {
                if self.target_type == 1 {
                    Outcome::rc(GRC_IVRESULT, vec![0i64.into(), "".into()])
                } else {
                    Outcome::ok(vec![self.prism_type.into(), self.prism_name.clone().into()])
                }
            }
            17032 => match (r.string(0), r.f64(1), r.i64(2), r.string(3)) {
                (Some(name), Some(c), Some(rt), Some(cr)) if !name.is_empty() && c.abs() < 1.0 => {
                    self.user_prisms.insert(name, UserPrism { add_const: c, refl_type: rt, creator: cr });
                    ok()
                }
                _ => bad(),
            },
            17033 => match r.string(0).and_then(|n| self.user_prisms.get(&n).cloned()) {
                Some(u) => Outcome::ok(vec![u.add_const.into(), u.refl_type.into(), u.creator.into()]),
                None => bad(),
            },
            17023 => match r.i64(0).and_then(|t| PRISMS.iter().find(|p| p.0 == t)) {
                Some(&(_, name, c, rt)) => Outcome::ok(vec![name.into(), f64::from(c).into(), rt.into()]),
                None => bad(),
            },
            17017 => {
                let busy = self.start_single();
                let (rc, hz, v, sd, _) = self.latest(Some(60_000));
                let mode = r.i64(0).unwrap_or(0);
                Outcome::rc(rc, vec![hz.into(), v.into(), sd.into(), mode.into()]).after(busy)
            }
            17018 => Outcome::ok(vec![self.meas_prg.into()]),
            17019 => self.set_long(r, |s, v| s.meas_prg = v),
            17021 => match r.i64(0) {
                Some(t @ 0..=1) => {
                    self.target_type = t;
                    if t == 1 {
                        self.lock = Lock::Out;
                    }
                    ok()
                }
                _ => bad(),
            },
            17022 => Outcome::ok(vec![self.target_type.into()]),
            17034 => Outcome::ok(vec![self.atr_setting.0.into()]),
            17035 => self.set_long(r, |s, v| s.atr_setting.0 = v),
            17036 => Outcome::ok(vec![self.atr_setting.1.into()]),
            17037 => self.set_long(r, |s, v| s.atr_setting.1 = v),
            17039 => Outcome::ok(vec![self.atr_setting.2.into()]),
            17040 => self.set_long(r, |s, v| s.atr_setting.2 = v),

            _ => Outcome { reply: Reply::com_error(GRC_COM_PROC_UNAVAIL), busy: 0.0 },
        }
    }

    /// True once after COM_SwitchOffTPS was answered.
    pub fn take_switch_off(&mut self) -> bool {
        self.misc.remove(&112).is_some()
    }

    fn set_long(&mut self, r: &Request, f: impl FnOnce(&mut Self, i64)) -> Outcome {
        match r.i64(0) {
            Some(v) => {
                f(self, v);
                ok()
            }
            None => bad(),
        }
    }

    fn store(&mut self, r: &Request) -> Outcome {
        match r.i64(0) {
            Some(v) => {
                self.misc.insert(r.rpc, vec![v.into()]);
                ok()
            }
            None => bad(),
        }
    }

    fn stored(&self, rpc: u32) -> Option<i64> {
        match self.misc.get(&rpc)?.first()? {
            Value::Long(v) => Some(*v),
            _ => None,
        }
    }

    fn do_measure(&mut self, r: &Request) -> Outcome {
        match r.i64(0) {
            Some(0) => {
                self.tracking = false;
                ok()
            }
            Some(1 | 6) => {
                self.tracking = false;
                self.start_single();
                ok()
            }
            Some(2 | 8 | 10) => {
                self.tracking = true;
                ok()
            }
            Some(3) => {
                self.tracking = false;
                self.dist = Dist::None;
                ok()
            }
            Some(4 | 11) => ok(),
            _ => bad(),
        }
    }

    fn make_positioning(&mut self, r: &Request) -> Outcome {
        let (Some(hz), Some(v)) = (r.f64(0), r.f64(1)) else { return bad() };
        if matches!(self.motor, Motor::Velocity { .. }) {
            return Outcome::rc(GRC_MOT_NOT_CONFIG, vec![]);
        }
        let Some((to, face2)) = self.dir_from_readings(hz, v) else { return bad() };
        let precise = r.i64(2) == Some(1);
        let atr = r.i64(3) == Some(1);
        let face_change = face2 != self.face2;
        let mut busy = Self::turn_time(self.aim, to) + if face_change { 0.5 } else { 0.0 } + if precise { 0.3 } else { 0.0 };
        self.lock = Lock::Out;
        self.aim = to;
        self.face2 = face2;
        if atr {
            if self.target_type != 0 {
                return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]).after(busy);
            }
            match self.atr_find(ATR_HALF_FOV, ATR_HALF_FOV) {
                Some(d) => {
                    busy += self.fine_adjust_time(self.aim.angle_to(d));
                    self.atr_aim_after(busy);
                }
                None => return Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(busy + 1.0),
            }
        }
        ok().after(busy)
    }

    /// AUT_ChangeFace. Observed on a TS20 with ATR on: 3.7 to 4.1 s (turn plus fine adjust).
    fn change_face(&mut self, r: &Request) -> Outcome {
        if matches!(self.motor, Motor::Velocity { .. }) {
            return Outcome::rc(GRC_MOT_NOT_CONFIG, vec![]);
        }
        let mut busy = 2.15 + 0.15 * self.rng.uniform();
        self.lock = Lock::Out;
        self.face2 = !self.face2;
        if r.i64(1) == Some(1) && self.target_type == 0 {
            match self.atr_find(ATR_HALF_FOV, ATR_HALF_FOV) {
                Some(d) => {
                    busy += self.fine_adjust_time(self.aim.angle_to(d));
                    self.atr_aim_after(busy);
                }
                None => return Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(busy + 1.0),
            }
        }
        ok().after(busy)
    }

    fn search(&mut self, half_hz: f64, half_v: f64) -> Outcome {
        if self.target_type != 0 {
            return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]);
        }
        let time = 1.0 + (half_hz + half_v) * 6.0;
        match self.atr_find(half_hz.max(ATR_HALF_FOV), half_v.max(ATR_HALF_FOV)) {
            Some(_) => {
                self.lock = Lock::Out;
                self.coarse_aim(time * 0.6);
                ok().after(time * 0.6)
            }
            None => Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(time),
        }
    }

    /// AUT_FineAdjust. With no prism in the window a TS20 searched for 26 s (20° x 10° window)
    /// before RC 8710; smaller windows are assumed to give up sooner.
    fn fine_adjust(&mut self, half_hz: f64, half_v: f64) -> Outcome {
        if self.target_type != 0 {
            return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]);
        }
        if self.lock == Lock::In {
            return ok().after(0.1);
        }
        match self.atr_find(half_hz, half_v) {
            Some(d) => {
                let busy = self.fine_adjust_time(self.aim.angle_to(d));
                self.atr_aim_after(busy);
                ok().after(busy)
            }
            None => Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after((2.0 + 46.0 * (half_hz + half_v)).min(26.0)),
        }
    }

    /// AUT_LockIn. A TS20 accepts it at once (RC 0) and reports the lock 0.3 to 4.3 s later in
    /// MOT_ReadLockStatus; it takes longer when the prism is further from the line of sight.
    fn lock_in(&mut self) -> Outcome {
        if !self.user_lock {
            return Outcome::rc(GRC_AUT_NO_LOCK, vec![]);
        }
        if self.target_type != 0 {
            return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]);
        }
        if matches!(self.lock, Lock::In | Lock::Acquiring { .. }) {
            return ok();
        }
        match self.atr_find(ATR_HALF_FOV, ATR_HALF_FOV) {
            Some(d) => {
                let off = self.aim.angle_to(d) / ATR_HALF_FOV;
                let ready = self.t + 0.3 + 0.2 * self.rng.uniform() + 3.5 * off.min(1.0);
                self.lock = Lock::Acquiring { ready };
                ok()
            }
            None => Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(1.0),
        }
    }

    /// The prism, if PowerSearch can detect it: prism mode, visible, within the PowerSearch
    /// range and within its vertical fan.
    fn ps_target(&self) -> Option<(Dir, f64)> {
        let (d, sd) = self.atr_sees_prism_anywhere()?;
        let (min, max) = if self.ps_range.2 { (self.ps_range.0, self.ps_range.1) } else { (0.0, PS_DEFAULT_MAX) };
        (sd >= min.max(1.5) && sd <= max).then_some((d, sd))
    }

    /// AUT_PS_SearchNext. Observed on a TS20: no prism, RC 8710 after 5.9 to 6.9 s (one turn);
    /// a prism just ahead in the search direction, RC 0 after 4.4 to 4.7 s; further round,
    /// 12.1 to 13.1 s (the TS20 completes the turn, then returns to the prism and checks it).
    fn power_search(&mut self, dir: f64) -> Outcome {
        if self.target_type != 0 {
            return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]);
        }
        let u = self.rng.uniform();
        match self.ps_target() {
            Some((d, _)) if (d.zen - FRAC_PI_2).abs() <= 0.35 => {
                let sweep = (dir * diff(d.az, self.aim.az)).rem_euclid(TAU);
                self.lock = Lock::Out;
                let busy = if sweep < 0.5 { 4.3 + sweep + 0.4 * u } else { 11.5 + 0.2 * sweep + 0.5 * u };
                self.coarse_aim(busy);
                ok().after(busy)
            }
            _ => Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(0.5 + TAU / PS_SPEED - 0.6 + 1.0 * u),
        }
    }

    fn power_search_window(&mut self) -> Outcome {
        if self.target_type != 0 {
            return Outcome::rc(GRC_AUT_NOT_ENABLED, vec![]);
        }
        let ([chz, cv, rhz, rv], enabled) = self.search_area;
        if !enabled {
            return Outcome::rc(GRC_AUT_NO_WORKING_AREA, vec![]);
        }
        // Observed on a TS20: a 90° x 20° window with the prism in it, RC 0 after 9.3 s.
        let time = 0.5 + 6.5 * rhz;
        match self.ps_target() {
            Some((d, _)) => {
                let (hz, v) = (self.hz_of(d), self.v_of(d));
                if diff(hz, chz).abs() <= rhz / 2.0 && (v - cv).abs() <= rv / 2.0 {
                    self.lock = Lock::Out;
                    let busy = 0.5 + 5.6 * rhz + 0.6 * (self.rng.uniform() - 0.5);
                    self.coarse_aim(busy);
                    ok().after(busy)
                } else {
                    Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(time)
                }
            }
            None => Outcome::rc(GRC_AUT_NO_TARGET, vec![]).after(time),
        }
    }

    // ---- date and time ----------------------------------------------------------------------

    /// Year, month, day, hour, minute, second, centisecond (UTC plus any offset set by
    /// CSV_SetDateTime).
    fn datetime(&self) -> [i64; 7] {
        let now =
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0) + self.clock_offset;
        civil(now)
    }

    fn set_datetime(&mut self, r: &Request) -> Outcome {
        let v: Option<Vec<i64>> = (0..6).map(|i| r.i64(i)).collect();
        let Some(v) = v else { return bad() };
        let (y, mo, d, h, mi, s) = (v[0], v[1], v[2], v[3], v[4], v[5]);
        if !(1..=12).contains(&mo) || !(1..=31).contains(&d) || h > 23 || mi > 59 || s > 59 {
            return bad();
        }
        let target = days_from_civil(y, mo, d) as f64 * 86_400.0 + (h * 3600 + mi * 60 + s) as f64;
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0);
        self.clock_offset = target - now;
        ok()
    }

    /// Places the prism in the scene (console and CLI).
    pub fn set_prism(&mut self, p: [f64; 3]) {
        self.scene.set_prism(p);
    }

    pub fn set_walk(&mut self, w: Walk) {
        let t = self.t;
        self.scene.set_walk(w, t);
    }

    /// One-line status for the console.
    pub fn status(&mut self) -> String {
        let (hz, v) = self.readings();
        let (pd, psd) = self.scene.prism_polar(self.t);
        let p = self.scene.prism_at(self.t);
        let lock = match self.lock {
            Lock::Out => "out",
            Lock::Acquiring { .. } => "locking in",
            Lock::In => "LOCKED",
            Lock::Predicting { .. } => "predicting",
        };
        format!(
            "power {} | Hz {:.4} gon V {:.4} gon face {} | target {} | lock {} (user lock {}, ATR {}) | tracking {} | laser {} | \
             prism E{:.2} N{:.2} U{:.2} ({:.2} m, at Hz reading {:.4} gon){} | battery {:.0}%",
            if self.powered { "on" } else { "OFF" },
            hz * 200.0 / PI,
            v * 200.0 / PI,
            if self.face2 { "II" } else { "I" },
            if self.target_type == 0 { format!("prism ({})", self.prism_name) } else { "reflectorless".into() },
            lock,
            self.user_lock,
            self.user_atr,
            self.tracking,
            self.laser,
            p[0],
            p[1],
            p[2],
            psd,
            self.hz_of(pd) * 200.0 / PI,
            if self.scene.visible(self.t) { "" } else { " HIDDEN" },
            self.battery,
        )
    }
}

/// Unix seconds to civil date-time (UTC).
fn civil(secs: f64) -> [i64; 7] {
    let total = secs.floor() as i64;
    let cs = ((secs - secs.floor()) * 100.0) as i64;
    let days = total.div_euclid(86_400);
    let sod = total.rem_euclid(86_400);
    // Howard Hinnant's civil_from_days.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    [y, m, d, sod / 3600, sod % 3600 / 60, sod % 60, cs]
}

fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::{parse_line, Line};

    fn inst() -> Instrument {
        Instrument::new(Config::default(), Scene::default())
    }

    fn ask(i: &mut Instrument, line: &str) -> (Reply, f64) {
        let Line::Request(r) = parse_line(line.as_bytes()) else { panic!("{line}") };
        let o = i.handle(&r);
        let t = i.t + o.busy;
        i.tick(t);
        (o.reply, o.busy)
    }

    fn text(i: &mut Instrument, line: &str) -> String {
        let (r, _) = ask(i, line);
        r.encode(0, i.precision)
    }

    fn num(r: &Reply, k: usize) -> f64 {
        match &r.values[k] {
            Value::Double(x) => *x,
            Value::Long(x) => *x as f64,
            v => panic!("{v:?}"),
        }
    }

    /// Hz/V readings that point at the prism.
    fn prism_hz_v(i: &Instrument) -> (f64, f64) {
        let (d, _) = i.scene.prism_polar(i.t);
        (i.hz_of(d), i.v_of(d))
    }

    #[test]
    fn identity_and_static_replies_match_a_real_ts20() {
        let mut i = inst();
        assert_eq!(text(&mut i, "%R1Q,0:"), "%R1P,0,0:0\r\n");
        assert_eq!(text(&mut i, "%R1Q,5004:"), "%R1P,0,0:0,\"TS20\"\r\n");
        assert_eq!(text(&mut i, "%R1Q,5034:"), "%R1P,0,0:0,11,0,0\r\n");
        assert_eq!(text(&mut i, "%R1Q,5035:"), "%R1P,0,0:0,950,3742\r\n");
        assert_eq!(text(&mut i, "%R1Q,5139:25"), "%R1P,0,0:0,1\r\n");
        assert_eq!(text(&mut i, "%R1Q,5139:44"), "%R1P,0,0:0,0\r\n");
        // Authentication licence (44) off → the optional 5105/5106 pair is refused, matching an
        // unlicensed TS20. Explicitly modelled rather than an accidental fall-through.
        assert_eq!(text(&mut i, "%R1Q,5105:"), "%R1P,3081,0:3081\r\n");
        assert_eq!(text(&mut i, "%R1Q,5106:\"QUJDREVGR0hJSks\",1"), "%R1P,3081,0:3081\r\n");
        assert_eq!(text(&mut i, "%R1Q,2007:"), "%R1P,0,0:0,1\r\n");
        assert_eq!(text(&mut i, "%R1Q,1058:"), "%R1P,0,0:0,0\r\n");
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,0\r\n");
        assert_eq!(text(&mut i, "%R1Q,17031:"), "%R1P,0,0:0,0,\"Leica Circ Prism\"\r\n");
        assert_eq!(text(&mut i, "%R1Q,5249:"), "%R1P,0,0:0,\"\",\"\",\"\",0\r\n");
        assert_eq!(text(&mut i, "%R1Q,9129:0"), "%R1P,0,0:0\r\n");
        assert_eq!(text(&mut i, "%R1Q,23669:0"), "%R1P,0,0:0\r\n");
        assert!(text(&mut i, "%R1Q,2029:").starts_with("%R1P,0,0:0,0.000000658,1013.25,12,7.5"));
        assert!(text(&mut i, "%R1Q,5039:").ends_with(",2,1\r\n"));
    }

    #[test]
    fn authentication_handshake_when_licence_44_is_configured() {
        // Play an auth-licensed Leica: 5139:44 → 1, and the 5105/5106 pair completes.
        let cfg = Config { licences: vec![25, 44], ..Config::default() };
        let mut i = Instrument::new(cfg, Scene::default());
        assert_eq!(text(&mut i, "%R1Q,5139:44"), "%R1P,0,0:0,1\r\n");
        // 5105 → RC 0 plus a single signed-32-bit challenge integer (docs/FIDELITY.md).
        let s = text(&mut i, "%R1Q,5105:");
        let body = s.trim_end().split(':').nth(1).unwrap();
        let f: Vec<&str> = body.split(',').collect();
        assert_eq!(f[0], "0", "{s}");
        assert_eq!(f.len(), 2, "5105 returns RC + one challenge: {s}");
        assert!(f[1].parse::<i32>().is_ok(), "challenge is a signed 32-bit int: {s}");
        // 5106 (base64 response + the challenge) is accepted with a bare RC 0.
        assert_eq!(text(&mut i, "%R1Q,5106:\"QUJDREVGR0hJSks\",1"), "%R1P,0,0:0\r\n");
    }

    #[test]
    fn get_angle1_has_the_ts20_layout() {
        let mut i = inst();
        let s = text(&mut i, "%R1Q,2003:1");
        let f: Vec<&str> = s.trim_end().split(':').nth(1).unwrap().split(',').collect();
        assert_eq!(f.len(), 10, "{s}");
        assert_eq!(f[3], "0.00000011920929");
        assert_eq!(f[7], "0.000003141592654");
        assert!(f[4].parse::<i64>().unwrap() > 3_000_000);
        assert_eq!(f[9], "0");
    }

    #[test]
    fn prism_and_target_settings_read_back_like_a_ts20() {
        let mut i = inst();
        text(&mut i, "%R1Q,17008:1");
        assert_eq!(text(&mut i, "%R1Q,17031:"), "%R1P,0,0:0,1,\"Leica Mini Prism\"\r\n");
        assert_eq!(text(&mut i, "%R1Q,2023:"), "%R1P,0,0:0,0.017500000074506\r\n");
        text(&mut i, "%R1Q,17021:1");
        text(&mut i, "%R1Q,2020:5");
        assert_eq!(text(&mut i, "%R1Q,17022:"), "%R1P,0,0:0,1\r\n");
        assert_eq!(text(&mut i, "%R1Q,2021:"), "%R1P,0,0:0,5\r\n");
        assert_eq!(text(&mut i, "%R1Q,17031:"), "%R1P,0,0:3,0,\"\"\r\n");
        assert_eq!(text(&mut i, "%R1Q,17008:99"), "%R1P,0,0:2\r\n");
    }

    #[test]
    fn unknown_rpc_is_unavailable_and_bad_params_are_rejected() {
        let mut i = inst();
        assert_eq!(text(&mut i, "%R1Q,4242:"), "%R1P,3081,0:3081\r\n");
        assert_eq!(text(&mut i, "%R1Q,1004:x"), "%R1P,0,0:2\r\n");
        assert_eq!(text(&mut i, "%R1Q,9027:1"), "%R1P,0,0:2\r\n");
    }

    #[test]
    fn positioning_turns_and_reads_back() {
        let mut i = inst();
        let (r, busy) = ask(&mut i, "%R1Q,9027:1.2500000000,1.5000000000,0,0,0");
        assert_eq!(r.rc, 0);
        assert!(busy > 0.4 && busy < 3.0, "{busy}");
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((num(&r, 0) - 1.25).abs() < 1e-5 && (num(&r, 1) - 1.5).abs() < 1e-5);
        // Face II: V > π.
        ask(&mut i, "%R1Q,9027:1.2500000000,4.7000000000,0,0,0");
        assert_eq!(text(&mut i, "%R1Q,2026:"), "%R1P,0,0:0,1\r\n");
    }

    #[test]
    fn change_face_keeps_the_line_of_sight() {
        let mut i = inst();
        ask(&mut i, "%R1Q,9027:1.0,1.4,0,0,0");
        let (_, busy) = ask(&mut i, "%R1Q,9028:0,0,0");
        assert!((1.5..2.6).contains(&busy), "{busy}");
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((num(&r, 0) - (1.0 + PI)).abs() < 1e-5);
        assert!((num(&r, 1) - (TAU - 1.4)).abs() < 1e-5);
    }

    #[test]
    fn prism_measurement_gives_the_range() {
        let mut i = inst();
        let (hz, v) = prism_hz_v(&i);
        ask(&mut i, &format!("%R1Q,9027:{hz},{v},0,0,0"));
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, busy) = ask(&mut i, "%R1Q,2108:19505,1");
        assert_eq!(r.rc, 0);
        assert!((0.9..1.5).contains(&busy), "{busy}");
        let truth = i.scene.prism_polar(i.t).1;
        assert!((num(&r, 2) - truth).abs() < 0.01, "{} vs {truth}", num(&r, 2));
    }

    #[test]
    fn pointing_away_from_the_prism_gives_angle_only() {
        let mut i = inst();
        let (hz, v) = prism_hz_v(&i);
        ask(&mut i, &format!("%R1Q,9027:{},{v},0,0,0", hz + 0.5));
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, _) = ask(&mut i, "%R1Q,2108:19505,1");
        assert_eq!(r.rc, GRC_TMC_ANGLE_OK);
        assert_eq!(num(&r, 2), 0.0);
    }

    #[test]
    fn get_simple_mea_with_short_wait_times_out_like_a_ts20() {
        let mut i = inst();
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, busy) = ask(&mut i, "%R1Q,2108:100,1");
        assert_eq!(r.encode(0, 15), "%R1P,0,0:6,0,0,0\r\n");
        assert!((busy - 0.1).abs() < 1e-9);
    }

    #[test]
    fn reflectorless_hits_the_ground() {
        let mut i = inst();
        text(&mut i, "%R1Q,17021:1");
        ask(&mut i, "%R1Q,9027:0.5,2.3,0,0,0");
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, _) = ask(&mut i, "%R1Q,2108:19505,1");
        assert_eq!(r.rc, 0);
        let expect = 1.6 / (PI - 2.3).cos();
        assert!((num(&r, 2) - expect).abs() < 0.02, "{} vs {expect}", num(&r, 2));
    }

    #[test]
    fn atr_positioning_snaps_to_a_nearby_prism_or_reports_no_target() {
        let mut i = inst();
        let (hz, v) = prism_hz_v(&i);
        let (r, _) = ask(&mut i, &format!("%R1Q,9027:{},{},0,1,0", hz + 0.005, v - 0.004));
        assert_eq!(r.rc, 0);
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((num(&r, 0) - hz).abs() < 2e-5);
        let (r, _) = ask(&mut i, &format!("%R1Q,9027:{},{v},0,1,0", hz + 1.0));
        assert_eq!(r.rc, GRC_AUT_NO_TARGET);
    }

    #[test]
    fn fine_adjust_lock_and_follow() {
        let mut i = inst();
        let (hz, v) = prism_hz_v(&i);
        ask(&mut i, &format!("%R1Q,9027:{},{v},0,0,0", hz + 0.01));
        assert_eq!(text(&mut i, "%R1Q,9013:"), "%R1P,0,0:8725\r\n");
        text(&mut i, "%R1Q,18005:1");
        text(&mut i, "%R1Q,18007:1");
        let (r, busy) = ask(&mut i, "%R1Q,9037:0.0174533,0.0174533,0");
        assert_eq!(r.rc, 0);
        assert!((1.4..2.0).contains(&busy), "{busy}");
        // Lock-in is accepted at once; the lock is reported a moment later.
        assert_eq!(ask(&mut i, "%R1Q,9013:"), (Reply::ok(vec![]), 0.0));
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,0\r\n");
        let t = i.t + 1.0;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,1\r\n");
        // The rod person walks; the telescope follows.
        i.set_walk(Walk::Circle { speed: 1.5 });
        let t = i.t + 5.0;
        i.tick(t);
        let (hz2, _) = prism_hz_v(&i);
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((num(&r, 0) - hz2).abs() < 1e-4);
        // Hidden: prediction, then lock lost.
        i.scene.prism_visible = false;
        let t = i.t + 0.2;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,2\r\n");
        let t = i.t + 2.0;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,0\r\n");
    }

    #[test]
    fn power_search_finds_the_prism_or_times_out() {
        let mut i = inst();
        let (r, busy) = ask(&mut i, "%R1Q,9051:1,0");
        assert_eq!(r.rc, 0);
        assert!((4.3..14.0).contains(&busy), "{busy}");
        // The search leaves the prism in the ATR field of view, not centred.
        let (hz, _) = prism_hz_v(&i);
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((num(&r, 0) - hz).abs() < ATR_HALF_FOV, "{} vs {hz}", num(&r, 0));
        i.scene.prism_visible = false;
        let (r, busy) = ask(&mut i, "%R1Q,9051:-1,0");
        assert_eq!(r.rc, GRC_AUT_NO_TARGET);
        assert!((5.8..7.0).contains(&busy), "{busy}");
    }

    #[test]
    fn velocity_mode_moves_the_telescope() {
        let mut i = inst();
        assert_eq!(text(&mut i, "%R1Q,6004:0.1,0"), "%R1P,0,0:1794\r\n");
        text(&mut i, "%R1Q,6001:1");
        text(&mut i, "%R1Q,6004:0.1,0");
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        let hz0 = num(&r, 0);
        let t = i.t + 2.0;
        i.tick(t);
        let (r, _) = ask(&mut i, "%R1Q,2107:1");
        assert!((diff(num(&r, 0), hz0) - 0.2).abs() < 1e-5);
        assert_eq!(text(&mut i, "%R1Q,9027:1,1.5,0,0,0"), "%R1P,0,0:1795\r\n");
        text(&mut i, "%R1Q,6002:0");
        assert_eq!(text(&mut i, "%R1Q,9027:1,1.5,0,0,0"), "%R1P,0,0:0\r\n");
    }

    #[test]
    fn coordinates_use_station_and_orientation() {
        let mut i = inst();
        text(&mut i, "%R1Q,2010:1000,2000,50,1.6");
        text(&mut i, "%R1Q,2012:1.5");
        let (d, _) = i.scene.prism_polar(i.t);
        let (hz, v) = (i.hz_of(d), i.v_of(d));
        ask(&mut i, &format!("%R1Q,9027:{hz},{v},0,0,0"));
        // Orient Hz to the true azimuth.
        text(&mut i, &format!("%R1Q,2113:{}", d.az));
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, _) = ask(&mut i, "%R1Q,2116:5000,1");
        assert_eq!(r.rc, 0);
        let p = i.scene.prism;
        assert!((num(&r, 0) - (1000.0 + p[0])).abs() < 0.01);
        assert!((num(&r, 1) - (2000.0 + p[1])).abs() < 0.01);
        // Ground point under the prism: station height + prism height - reflector height.
        assert!((num(&r, 2) - (50.0 + p[2] - 1.5)).abs() < 0.01, "{}", num(&r, 2));
    }

    #[test]
    fn double_precision_is_applied_by_the_caller() {
        let mut i = inst();
        text(&mut i, "%R1Q,107:4");
        assert_eq!(text(&mut i, "%R1Q,108:"), "%R1P,0,0:0,4\r\n");
        let s = text(&mut i, "%R1Q,2107:1");
        let hz = s.split(':').nth(1).unwrap().split(',').nth(1).unwrap();
        assert!(hz.split('.').nth(1).map_or(0, str::len) <= 4, "{s}");
    }

    #[test]
    fn date_time_roundtrip() {
        let mut i = inst();
        text(&mut i, "%R1Q,5007:2030,'03','04','05','06','07'");
        let s = text(&mut i, "%R1Q,5008:");
        assert!(s.starts_with("%R1P,0,0:0,2030,'03','04','05','06','0"), "{s}");
        assert_eq!(civil(0.0)[..6], [1970, 1, 1, 0, 0, 0]);
        assert_eq!(days_from_civil(2000, 3, 1), 11_017);
    }

    #[test]
    fn every_rpc_survives_any_parameters() {
        let params = ["", "x", "-1", "1e308,-1e308,nan,inf,0", "\"a\",\"b\",1,\"c\"", "99999999999999999999", "1,1,1,1,1,1,1,1,1"];
        for rpc in 0..30_000u32 {
            for p in params {
                let mut i = inst();
                let line = format!("%R1Q,{rpc}:{p}");
                let Line::Request(r) = parse_line(line.as_bytes()) else { panic!("{line}") };
                let o = i.handle(&r);
                assert!(o.busy.is_finite() && o.busy >= 0.0 && o.busy < 30.0, "{line}: busy {}", o.busy);
                let text = o.reply.encode(0, i.precision);
                assert!(
                    text.starts_with("%R1P,") && text.ends_with("\r\n") && !text.contains("NaN") && !text.contains("inf"),
                    "{line}: {text}"
                );
            }
        }
    }

    #[test]
    fn undocumented_replies_seen_on_a_ts20() {
        let mut i = inst();
        assert_eq!(text(&mut i, "%R1Q,6043:1.0"), "%R1P,0,0:0\r\n");
        assert_eq!(text(&mut i, "%R1Q,9067:4"), "%R1P,0,0:0\r\n");
        let (r, busy) = ask(&mut i, "%R1Q,5245:");
        assert_eq!(r.encode(0, 15), "%R1P,0,0:26,0\r\n");
        assert!((busy - 1.03).abs() < 1e-9);
        assert_eq!(text(&mut i, "%R1Q,2031:"), "%R1P,0,0:0,1,6378000,0.13\r\n");
    }

    /// Requests in the order a field controller sent them to a real TS20: lock-mode set-up,
    /// PowerSearch, fine adjust, lock-in, then the continuous measuring cycle.
    fn search_and_lock(i: &mut Instrument) {
        for q in ["%R1Q,2008:3,1", "%R1Q,17021:0", "%R1Q,2020:6", "%R1Q,17008:1", "%R1Q,1004:0", "%R1Q,18005:0"] {
            assert_eq!(ask(i, q).0.rc, 0, "{q}");
        }
        for q in ["%R1Q,2020:6", "%R1Q,18007:1", "%R1Q,6043:1.0", "%R1Q,9067:4", "%R1Q,9103:1"] {
            assert_eq!(ask(i, q).0.rc, 0, "{q}");
        }
        for q in ["%R1Q,2008:3,1", "%R1Q,18007:0", "%R1Q,2008:3,1", "%R1Q,9051:1,0"] {
            assert_eq!(ask(i, q).0.rc, 0, "{q}");
        }
        for q in ["%R1Q,2008:3,1", "%R1Q,18007:0", "%R1Q,9037:0.349066,0.174533,0", "%R1Q,18007:1", "%R1Q,9013:"] {
            assert_eq!(ask(i, q).0.rc, 0, "{q}");
        }
        let t0 = i.t;
        while text(i, "%R1Q,6021:") != "%R1P,0,0:0,1\r\n" {
            ask(i, "%R1Q,2003:1");
            let t = i.t + 0.6;
            i.tick(t);
            assert!(i.t - t0 < 5.0, "no lock after 5 s");
        }
    }

    #[test]
    fn continuous_measuring_while_locked_matches_the_ts20_cycle() {
        let mut i = inst();
        search_and_lock(&mut i);
        // First distance: about 0.5 s while the EDM starts (a 501 ms wait may time out).
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, busy) = ask(&mut i, "%R1Q,2108:1504,1");
        assert_eq!(r.rc, 0);
        assert!((0.4..0.6).contains(&busy), "{busy}");
        let truth = i.scene.prism_polar(i.t).1;
        assert!((num(&r, 2) - truth).abs() < 0.01);
        // Then each cycle answers within tens of ms, about 1.3 distances per second.
        for _ in 0..20 {
            assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,1\r\n");
            ask(&mut i, "%R1Q,2008:1,1");
            let (r, busy) = ask(&mut i, "%R1Q,2108:501,1");
            assert_eq!(r.rc, 0);
            assert!(busy < 0.1, "{busy}");
            let t = i.t + 0.6;
            i.tick(t);
        }
    }

    #[test]
    fn fast_prism_gives_1284_and_obstruction_loses_the_lock() {
        let mut i = inst();
        search_and_lock(&mut i);
        ask(&mut i, "%R1Q,2008:1,1");
        ask(&mut i, "%R1Q,2108:1504,1");
        // 30 m out, walking 6 m/s across the line of sight: 0.2 rad/s.
        i.set_walk(Walk::Circle { speed: 6.0 });
        let mut rough = 0;
        for _ in 0..10 {
            let t = i.t + 0.6;
            i.tick(t);
            ask(&mut i, "%R1Q,2008:1,1");
            let (r, _) = ask(&mut i, "%R1Q,2108:501,1");
            assert!(r.rc == 0 || r.rc == GRC_TMC_ACCURACY_GUARANTEE);
            assert!(num(&r, 2) > 29.0, "values come with RC 1284");
            rough += usize::from(r.rc == GRC_TMC_ACCURACY_GUARANTEE);
        }
        assert_eq!(rough, 10);
        // Still: no 1284. Then hidden: prediction, lost, and no relock when it reappears.
        i.set_walk(Walk::Still);
        let t = i.t + 1.0;
        i.tick(t);
        ask(&mut i, "%R1Q,2008:1,1");
        assert_eq!(ask(&mut i, "%R1Q,2108:501,1").0.rc, 0);
        i.scene.prism_visible = false;
        let t = i.t + 0.7;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,2\r\n");
        let t = i.t + 1.2;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,0\r\n");
        i.scene.prism_visible = true;
        let t = i.t + 30.0;
        i.tick(t);
        assert_eq!(text(&mut i, "%R1Q,6021:"), "%R1P,0,0:0,0\r\n");
    }

    #[test]
    fn atr_shot_and_fine_adjust_with_no_prism() {
        let mut i = inst();
        let (hz, v) = prism_hz_v(&i);
        ask(&mut i, &format!("%R1Q,9027:{},{v},0,0,0", hz + 0.004));
        text(&mut i, "%R1Q,18005:1");
        let (r, busy) = ask(&mut i, "%R1Q,9037:0.349066,0.174533,0");
        assert_eq!(r.rc, 0);
        assert!((1.4..1.8).contains(&busy), "{busy}");
        ask(&mut i, "%R1Q,2008:1,1");
        let (r, busy) = ask(&mut i, "%R1Q,2108:9506,1");
        assert_eq!(r.rc, 0);
        assert!((0.9..1.1).contains(&busy), "{busy}");
        i.scene.prism_visible = false;
        let (r, busy) = ask(&mut i, "%R1Q,9037:0.349066,0.174533,0");
        assert_eq!(r.rc, GRC_AUT_NO_TARGET);
        assert!((busy - 26.0).abs() < 1e-9);
        // Face change with ATR: turn plus fine adjust, 3.7 to 4.1 s on a TS20.
        i.scene.prism_visible = true;
        let (_, busy) = ask(&mut i, "%R1Q,9028:0,1,0");
        assert!((3.5..4.3).contains(&busy), "{busy}");
    }

    #[test]
    fn switch_off_is_reported_once() {
        let mut i = inst();
        text(&mut i, "%R1Q,112:0");
        assert!(i.take_switch_off());
        assert!(!i.take_switch_off());
    }
}
