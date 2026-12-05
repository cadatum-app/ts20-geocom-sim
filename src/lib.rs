//! Leica TS20 GeoCOM simulator.
//!
//! - [`frame`]: GeoCOM ASCII request parsing and reply formatting.
//! - [`scene`]: the world around the instrument (prism, ground, walls).
//! - [`instrument`]: the simulated TS20 and one handler per RPC.
//! - [`server`]: TCP and serial (Bluetooth SPP) transports with realistic timing.
//!
//! Library use without any I/O:
//!
//! ```
//! use ts20_sim::{instrument::{Config, Instrument}, scene::Scene};
//! let mut ts = ts20_sim::Simulator::new(Instrument::new(Config::default(), Scene::default()));
//! assert_eq!(ts.request("%R1Q,5004:"), Some("%R1P,0,0:0,\"TS20\"\r\n".to_string()));
//! ```

pub mod frame;
pub mod instrument;
pub mod scene;
pub mod server;

use frame::{parse_line, Line};
use instrument::Instrument;

/// Synchronous wrapper: one request line in, one reply line out, on a simulated clock that
/// advances by the instrument's work time (no sleeping).
pub struct Simulator {
    pub inst: Instrument,
}

impl Simulator {
    pub fn new(inst: Instrument) -> Self {
        Self { inst }
    }

    /// Answers one request line (terminator optional). None for blank or non-GeoCOM lines,
    /// or while the instrument is off.
    pub fn request(&mut self, line: &str) -> Option<String> {
        let Line::Request(r) = parse_line(line.as_bytes()) else { return None };
        if !self.inst.powered {
            return None;
        }
        let o = self.inst.handle(&r);
        let text = o.reply.encode(r.trid.unwrap_or(0), self.inst.precision);
        let t = self.inst.t + o.busy;
        self.inst.tick(t);
        if self.inst.take_switch_off() {
            self.inst.power_off();
        }
        Some(text)
    }

    /// Lets simulated time pass (s).
    pub fn wait(&mut self, seconds: f64) {
        let t = self.inst.t + seconds;
        self.inst.tick(t);
    }
}
