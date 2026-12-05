//! The simulated world around the instrument: a prism the rod person holds, and surfaces that
//! the reflectorless EDM can hit (flat ground and a ring of wall around the station).
//!
//! Frame: east, north, up, in metres, with the origin at the ground mark under the instrument.
//! The telescope's tilting axis is `instrument_height` above the mark.

use std::f64::consts::{PI, TAU};

/// Wraps an angle into `0..2π`.
pub fn norm(a: f64) -> f64 {
    let r = a.rem_euclid(TAU);
    if r >= TAU {
        0.0
    } else {
        r
    }
}

/// Smallest signed difference `a - b`, in `-π..π`.
pub fn diff(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(TAU);
    if d > PI {
        d - TAU
    } else {
        d
    }
}

/// A direction from the telescope: azimuth (clockwise from north) and zenith angle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Dir {
    pub az: f64,
    pub zen: f64,
}

impl Dir {
    pub fn unit(self) -> [f64; 3] {
        let s = self.zen.sin();
        [s * self.az.sin(), s * self.az.cos(), self.zen.cos()]
    }

    /// Angle between two directions.
    pub fn angle_to(self, o: Dir) -> f64 {
        let (a, b) = (self.unit(), o.unit());
        let dot = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1.0, 1.0);
        dot.acos()
    }
}

/// How the rod person moves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Walk {
    Still,
    /// Walks a circle around the station at constant range, at this speed (m/s).
    Circle {
        speed: f64,
    },
    /// Stake-out style: walks at this speed (m/s) to a point, stands there 8 to 30 s, walks to the
    /// next one. The points stay within the area around where the walk started.
    Roam {
        speed: f64,
    },
}

/// One leg of a roam: walk from `from` to `to`, arriving at `arrive`, then stand until `leave`
/// (times relative to the start of the walk).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Leg {
    depart: f64,
    arrive: f64,
    leave: f64,
    from: [f64; 3],
    to: [f64; 3],
}

/// A roam is planned this far ahead (s).
const ROAM_PLAN: f64 = 72.0 * 3600.0;

#[derive(Debug, Clone)]
pub struct Scene {
    pub instrument_height: f64,
    /// Prism centre (E, N, up), at walk time 0.
    pub prism: [f64; 3],
    /// False when something blocks the line of sight (a vehicle, a tree, the rod person's body).
    pub prism_visible: bool,
    /// Repeating obstruction: every `.0` seconds the line of sight is blocked for `.1` seconds.
    pub blink: Option<(f64, f64)>,
    pub walk: Walk,
    walk_t0: f64,
    walk_from: [f64; 3],
    roam: Vec<Leg>,
    /// Seed for planning roams.
    pub seed: u64,
    /// Reflectorless surfaces: a vertical wall ring around the station.
    pub wall_radius: f64,
    pub wall_height: f64,
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            instrument_height: 1.6,
            prism: [18.0, 24.0, 1.5],
            prism_visible: true,
            blink: None,
            walk: Walk::Still,
            walk_t0: 0.0,
            walk_from: [18.0, 24.0, 1.5],
            roam: Vec::new(),
            seed: 1,
            wall_radius: 60.0,
            wall_height: 12.0,
        }
    }
}

impl Scene {
    /// Prism position at simulation time `t` (seconds).
    pub fn prism_at(&self, t: f64) -> [f64; 3] {
        match self.walk {
            Walk::Still => self.prism,
            Walk::Circle { speed } => {
                let [e, n, u] = self.walk_from;
                let r = e.hypot(n).max(0.5);
                let a0 = e.atan2(n);
                let a = a0 + speed * (t - self.walk_t0) / r;
                [r * a.sin(), r * a.cos(), u]
            }
            Walk::Roam { .. } => {
                let dt = t - self.walk_t0;
                let k = self.roam.partition_point(|l| l.leave <= dt);
                let Some(l) = self.roam.get(k) else { return self.roam.last().map_or(self.walk_from, |l| l.to) };
                if dt >= l.arrive {
                    l.to
                } else {
                    let f = ((dt - l.depart) / (l.arrive - l.depart)).clamp(0.0, 1.0);
                    [0, 1, 2].map(|i| l.from[i] + f * (l.to[i] - l.from[i]))
                }
            }
        }
    }

    /// True when nothing blocks the line of sight to the prism at time `t`.
    pub fn visible(&self, t: f64) -> bool {
        match self.blink {
            Some((every, dur)) if every > 0.0 && t > 0.0 => self.prism_visible && t.rem_euclid(every) < every - dur,
            _ => self.prism_visible,
        }
    }

    /// Plans a roam from `from`: points within the sector and range band around it.
    fn plan_roam(&mut self, from: [f64; 3], speed: f64) {
        let mut rng = Rng::new(self.seed ^ 0x5EED);
        let r0 = from[0].hypot(from[1]).max(2.0);
        let a0 = from[0].atan2(from[1]);
        let (rmin, rmax) = ((0.5 * r0).max(3.0), (1.5 * r0).max(10.0));
        let speed = speed.max(0.05);
        let (mut t, mut here) = (0.0, from);
        self.roam.clear();
        while t < ROAM_PLAN {
            let r = rmin + (rmax - rmin) * rng.uniform();
            let a = a0 + (rng.uniform() - 0.5) * PI / 2.0;
            let to = [r * a.sin(), r * a.cos(), from[2]];
            let walk = (to[0] - here[0]).hypot(to[1] - here[1]) / speed;
            let dwell = 8.0 + 22.0 * rng.uniform();
            let leg = Leg { depart: t, arrive: t + walk, leave: t + walk + dwell, from: here, to };
            self.roam.push(leg);
            t = leg.leave;
            here = to;
        }
    }

    /// Places the prism (and stops any walk).
    pub fn set_prism(&mut self, p: [f64; 3]) {
        self.prism = p;
        self.walk = Walk::Still;
    }

    /// Starts or stops walking from where the prism is at time `t`.
    pub fn set_walk(&mut self, walk: Walk, t: f64) {
        let here = self.prism_at(t);
        self.prism = here;
        self.walk_from = here;
        self.walk_t0 = t;
        self.walk = walk;
        if let Walk::Roam { speed } = walk {
            self.plan_roam(here, speed);
        }
    }

    /// Direction and slope distance from the telescope to the prism at time `t`.
    pub fn prism_polar(&self, t: f64) -> (Dir, f64) {
        let [e, n, u] = self.prism_at(t);
        let dz = u - self.instrument_height;
        let hd = e.hypot(n);
        (Dir { az: norm(e.atan2(n)), zen: hd.atan2(dz) }, hd.hypot(dz))
    }

    /// Distance along a line of sight to the first reflectorless surface, if any.
    pub fn reflectorless_hit(&self, d: Dir) -> Option<f64> {
        let [ue, un, uz] = d.unit();
        let h = self.instrument_height;
        let mut best: Option<f64> = None;
        // Ground plane (up = 0).
        if uz < -1e-9 {
            best = Some(h / -uz);
        }
        // Wall ring: horizontal distance reaches the radius.
        let horiz = ue.hypot(un);
        if horiz > 1e-9 {
            let t = self.wall_radius / horiz;
            let z = h + t * uz;
            if (0.0..=self.wall_height).contains(&z) {
                best = Some(best.map_or(t, |b| b.min(t)));
            }
        }
        best
    }
}

/// Small deterministic PRNG (SplitMix64) with a Gaussian helper. Not cryptographic.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `0..1`.
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angles_wrap() {
        assert!((norm(-0.1) - (TAU - 0.1)).abs() < 1e-12);
        assert!((diff(0.1, TAU - 0.1) - 0.2).abs() < 1e-12);
        assert!((diff(TAU - 0.1, 0.1) + 0.2).abs() < 1e-12);
    }

    #[test]
    fn prism_polar_is_consistent() {
        let s = Scene { prism: [30.0, 40.0, 1.6], ..Scene::default() };
        let (d, sd) = s.prism_polar(0.0);
        assert!((sd - 50.0).abs() < 1e-9);
        assert!((d.zen - PI / 2.0).abs() < 1e-9);
        assert!((d.az - 30f64.atan2(40.0)).abs() < 1e-12);
    }

    #[test]
    fn reflectorless_hits_ground_then_wall_then_nothing() {
        let s = Scene::default();
        // Looking 45° down: hits the ground at 1.6 * sqrt(2).
        let g = s.reflectorless_hit(Dir { az: 0.0, zen: 3.0 * PI / 4.0 }).unwrap();
        assert!((g - 1.6 * 2f64.sqrt()).abs() < 1e-9);
        // Level: hits the wall at its radius.
        assert!((s.reflectorless_hit(Dir { az: 1.0, zen: PI / 2.0 }).unwrap() - 60.0).abs() < 1e-9);
        // Steeply up: sky.
        assert_eq!(s.reflectorless_hit(Dir { az: 1.0, zen: 0.3 }), None);
    }

    #[test]
    fn roam_walks_between_points_and_stands_at_them() {
        let mut s = Scene::default();
        s.set_walk(Walk::Roam { speed: 1.0 }, 100.0);
        assert_eq!(s.prism_at(100.0), [18.0, 24.0, 1.5]);
        let l = s.roam[0];
        let mid = s.prism_at(100.0 + (l.depart + l.arrive) / 2.0);
        assert!((mid[0] - (l.from[0] + l.to[0]) / 2.0).abs() < 1e-9);
        assert_eq!(s.prism_at(100.0 + l.arrive + 1.0), l.to);
        // Speed is respected and every point stays in the working area.
        for w in s.roam.windows(2) {
            assert!(w[1].depart == w[0].leave && w[1].from == w[0].to);
        }
        // The walk starts 30 m out, so points stay 15 to 45 m out.
        assert!(s.roam.iter().all(|l| (15.0..=45.0).contains(&l.to[0].hypot(l.to[1]))));
        assert!(s.roam.last().unwrap().leave >= ROAM_PLAN);
    }

    #[test]
    fn blink_blocks_the_prism_periodically() {
        let s = Scene { blink: Some((60.0, 5.0)), ..Scene::default() };
        assert!(s.visible(10.0) && s.visible(54.9));
        assert!(!s.visible(56.0) && !s.visible(119.0));
        assert!(s.visible(121.0));
    }

    #[test]
    fn walking_keeps_range() {
        let mut s = Scene::default();
        s.set_walk(Walk::Circle { speed: 1.0 }, 0.0);
        let r0 = s.prism_polar(0.0).1;
        let (d10, r10) = s.prism_polar(10.0);
        assert!((r0 - r10).abs() < 1e-9);
        assert!(diff(d10.az, s.prism_polar(0.0).0.az) > 0.0);
    }
}
