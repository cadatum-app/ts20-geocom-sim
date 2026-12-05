//! Transports and timing: serves the simulated instrument over TCP and serial ports.
//!
//! Requests are executed one at a time across all connections, like a real instrument, and
//! each reply is delayed by the instrument's work time plus link latency.

use std::fs::File;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::frame::{parse_line, Line, LineBuffer};
use crate::instrument::Instrument;

/// Link latency model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Latency {
    /// Typical TS20 response times per RPC over Bluetooth, with jitter.
    Real,
    /// A fixed delay (ms).
    Fixed(f64),
}

#[derive(Debug, Clone)]
pub struct Options {
    pub latency: Latency,
    /// No delays at all: work time is skipped on the simulation clock (tests, CI).
    pub fast: bool,
    pub quiet: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self { latency: Latency::Real, fast: false, quiet: false }
    }
}

/// Everything the connections share.
pub struct Shared {
    pub inst: Mutex<Instrument>,
    exec: Mutex<()>,
    start: Instant,
    skipped: Mutex<f64>,
    pub opts: Options,
    log: Option<Mutex<File>>,
    /// Bumped by `drop_links`; sessions started under an older value close.
    generation: AtomicU64,
    jitter: Mutex<crate::scene::Rng>,
    /// Traffic since start: requests answered, bytes received and sent, connections opened.
    pub stats: Stats,
}

#[derive(Default)]
pub struct Stats {
    pub requests: AtomicU64,
    pub bytes_in: AtomicU64,
    pub bytes_out: AtomicU64,
    pub connections: AtomicU64,
}

impl Shared {
    pub fn new(inst: Instrument, opts: Options, log: Option<File>) -> Arc<Self> {
        let seed = inst.cfg.seed ^ 0xA5A5;
        Arc::new(Self {
            inst: Mutex::new(inst),
            exec: Mutex::new(()),
            start: Instant::now(),
            skipped: Mutex::new(0.0),
            opts,
            log: log.map(Mutex::new),
            generation: AtomicU64::new(0),
            jitter: Mutex::new(crate::scene::Rng::new(seed)),
            stats: Stats::default(),
        })
    }

    /// Simulation time (s).
    pub fn now(&self) -> f64 {
        self.start.elapsed().as_secs_f64() + *lock(&self.skipped)
    }

    /// The instrument, with its clock brought up to date.
    pub fn instrument(&self) -> MutexGuard<'_, Instrument> {
        let now = self.now();
        let mut i = lock(&self.inst);
        i.tick(now);
        i
    }

    /// One line of traffic totals for the console.
    pub fn stats_text(&self) -> String {
        let s = &self.stats;
        let secs = self.start.elapsed().as_secs_f64().max(1e-3);
        let req = s.requests.load(Ordering::Relaxed);
        let (bi, bo) = (s.bytes_in.load(Ordering::Relaxed), s.bytes_out.load(Ordering::Relaxed));
        format!(
            "up {:.0} s | {req} requests ({:.2}/s) | received {bi} B ({:.0} B/s), sent {bo} B ({:.0} B/s) | {} connections",
            secs,
            req as f64 / secs,
            bi as f64 / secs,
            bo as f64 / secs,
            s.connections.load(Ordering::Relaxed)
        )
    }

    /// Closes every open connection, like the radio link dropping. Serial ports are reopened.
    pub fn drop_links(&self) {
        self.generation.fetch_add(1, Ordering::SeqCst);
    }

    fn latency(&self, rpc: u32) -> f64 {
        match self.opts.latency {
            Latency::Fixed(ms) => ms / 1000.0,
            Latency::Real => {
                // Median response times measured on a TS20 over Bluetooth SPP (ms), less the
                // instrument's own work time, which `busy` adds.
                let base = match rpc {
                    1004 => 210.0,
                    2003 => 62.0,
                    5004 => 58.0,
                    5003 => 60.0,
                    2008 | 2021 | 5035 => 42.0,
                    0 | 2007 | 17031 | 9103 => 42.0,
                    9013 => 52.0,
                    2126 | 5039 | 6021 | 17022 => 34.0,
                    5034 | 5139 | 17008 | 17021 | 18005 | 18007 => 30.0,
                    2020 | 2031 | 9031 => 26.0,
                    2108 => 25.0,
                    _ => 38.0,
                };
                base * (0.75 + 0.5 * lock(&self.jitter).uniform()) / 1000.0
            }
        }
    }

    /// Executes one request line and returns the reply to send, if any.
    pub fn execute(&self, line: &[u8], peer: &str) -> Option<String> {
        let req = match parse_line(line) {
            Line::Request(r) => r,
            Line::Empty => return None,
            Line::Malformed(text) => {
                self.note(peer, &text, None, 0.0);
                return None;
            }
        };
        let _one_at_a_time = lock(&self.exec);
        let t0 = Instant::now();
        let (text, busy, off) = {
            let mut i = self.instrument();
            if !i.powered {
                drop(i);
                self.note(peer, &String::from_utf8_lossy(line), Some("(instrument is off: no reply)"), 0.0);
                return None;
            }
            let o = i.handle(&req);
            let text = o.reply.encode(req.trid.unwrap_or(0), i.precision);
            (text, o.busy, i.take_switch_off())
        };
        if self.opts.fast {
            *lock(&self.skipped) += busy;
        } else {
            let wait = busy + self.latency(req.rpc);
            thread::sleep(Duration::from_secs_f64(wait.max(0.0)));
        }
        if off {
            lock(&self.inst).power_off();
        }
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        self.note(peer, &String::from_utf8_lossy(line), Some(text.trim_end()), ms);
        Some(text)
    }

    fn note(&self, peer: &str, req: &str, reply: Option<&str>, ms: f64) {
        let req = req.trim();
        if !self.opts.quiet {
            match reply {
                Some(r) => println!("{} {peer:<22} {req:<40} -> {r}  ({ms:.0} ms)", clock_text()),
                None => println!("{} {peer:<22} {req:<40} (not a GeoCOM request: ignored)", clock_text()),
            }
        }
        if let Some(f) = &self.log {
            let utc_ms = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0);
            let line = format!(
                "{{\"utc_ms\":{utc_ms},\"peer\":{},\"request\":{},\"reply\":{},\"ms\":{ms:.1}}}\n",
                json_str(peer),
                json_str(req),
                reply.map_or("null".into(), json_str)
            );
            let _ = lock(f).write_all(line.as_bytes());
        }
    }

    pub fn event(&self, text: &str) {
        println!("{} {text}", clock_text());
        if let Some(f) = &self.log {
            let utc_ms = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0);
            let _ = lock(f).write_all(format!("{{\"utc_ms\":{utc_ms},\"event\":{}}}\n", json_str(text)).as_bytes());
        }
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn json_str(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            '\r' => o.push_str("\\r"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

fn clock_text() -> String {
    let ms = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0) as u64;
    let s = ms / 1000;
    format!("{:02}:{:02}:{:02}.{:03}", s / 3600 % 24, s / 60 % 60, s % 60, ms % 1000)
}

/// A byte stream the session loop can serve.
trait Link {
    /// Reads available bytes; Ok(None) when nothing arrived before the poll timeout.
    fn poll_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>>;
    fn send(&mut self, b: &[u8]) -> io::Result<()>;
}

impl Link for TcpStream {
    fn poll_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
        match self.read(buf) {
            Ok(0) => Err(io::Error::new(ErrorKind::UnexpectedEof, "client closed the connection")),
            Ok(n) => Ok(Some(n)),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => Ok(None),
            Err(e) => Err(e),
        }
    }
    fn send(&mut self, b: &[u8]) -> io::Result<()> {
        self.write_all(b)?;
        self.flush()
    }
}

struct Serial(Box<dyn serialport::SerialPort>);

impl Link for Serial {
    fn poll_read(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
        match self.0.read(buf) {
            Ok(0) => Ok(None),
            Ok(n) => Ok(Some(n)),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => Ok(None),
            Err(e) => Err(e),
        }
    }
    fn send(&mut self, b: &[u8]) -> io::Result<()> {
        self.0.write_all(b)?;
        self.0.flush()
    }
}

/// Serves one connection until it closes, fails, or the links are dropped.
fn session(shared: &Shared, link: &mut dyn Link, peer: &str) -> io::Result<()> {
    let gen = shared.generation.load(Ordering::SeqCst);
    shared.stats.connections.fetch_add(1, Ordering::Relaxed);
    let mut lines = LineBuffer::default();
    let mut buf = [0u8; 4096];
    loop {
        if shared.generation.load(Ordering::SeqCst) != gen {
            return Err(io::Error::new(ErrorKind::ConnectionAborted, "link dropped from the console"));
        }
        let Some(n) = link.poll_read(&mut buf)? else { continue };
        shared.stats.bytes_in.fetch_add(n as u64, Ordering::Relaxed);
        for line in lines.push(&buf[..n]) {
            if let Some(reply) = shared.execute(&line, peer) {
                if shared.generation.load(Ordering::SeqCst) != gen {
                    return Err(io::Error::new(ErrorKind::ConnectionAborted, "link dropped from the console"));
                }
                link.send(reply.as_bytes())?;
                shared.stats.requests.fetch_add(1, Ordering::Relaxed);
                shared.stats.bytes_out.fetch_add(reply.len() as u64, Ordering::Relaxed);
            }
        }
    }
}

/// Listens for GeoCOM clients on a TCP address. Returns the bound address.
pub fn serve_tcp(shared: Arc<Shared>, addr: &str) -> io::Result<SocketAddr> {
    let listener = TcpListener::bind(addr)?;
    let local = listener.local_addr()?;
    thread::spawn(move || {
        for conn in listener.incoming() {
            let Ok(mut stream) = conn else { continue };
            let shared = shared.clone();
            thread::spawn(move || {
                let peer = format!("tcp {}", stream.peer_addr().map(|a| a.to_string()).unwrap_or_default());
                let _ = stream.set_nodelay(true);
                let _ = stream.set_read_timeout(Some(Duration::from_millis(100)));
                shared.event(&format!("{peer}: client connected"));
                let r = session(&shared, &mut stream, &peer);
                let _ = stream.shutdown(std::net::Shutdown::Both);
                shared.event(&format!("{peer}: closed ({})", r.err().map_or("".into(), |e| e.to_string())));
            });
        }
    });
    Ok(local)
}

/// Serves a serial port (a Bluetooth SPP port, a virtual null-modem pair, or a USB serial
/// cable), reopening it whenever it fails or the links are dropped.
pub fn serve_serial(shared: Arc<Shared>, path: String, baud: u32) {
    thread::spawn(move || {
        let peer = format!("serial {path}");
        let mut reported = false;
        loop {
            let opened = serialport::new(&path, baud)
                .data_bits(serialport::DataBits::Eight)
                .parity(serialport::Parity::None)
                .stop_bits(serialport::StopBits::One)
                .flow_control(serialport::FlowControl::None)
                .timeout(Duration::from_millis(50))
                .open();
            match opened {
                Ok(port) => {
                    reported = false;
                    shared.event(&format!("{peer}: open at {baud} baud, waiting for requests"));
                    let mut s = Serial(port);
                    let _ = s.0.write_data_terminal_ready(true);
                    let r = session(&shared, &mut s, &peer);
                    drop(s);
                    shared.event(&format!("{peer}: closed ({}); reopening", r.err().map_or("".into(), |e| e.to_string())));
                    thread::sleep(Duration::from_secs(1));
                }
                Err(e) => {
                    if !reported {
                        shared.event(&format!("{peer}: cannot open ({e}); retrying every 2 s"));
                        reported = true;
                    }
                    thread::sleep(Duration::from_secs(2));
                }
            }
        }
    });
}
