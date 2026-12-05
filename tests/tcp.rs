//! End to end over TCP sockets, in fast mode.

use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::sync::Arc;
use std::time::Duration;

use ts20_sim::instrument::{Config, Instrument};
use ts20_sim::scene::Scene;
use ts20_sim::server::{serve_tcp, Latency, Options, Shared};

fn start() -> (Arc<Shared>, String) {
    let shared = Shared::new(
        Instrument::new(Config::default(), Scene::default()),
        Options { latency: Latency::Fixed(0.0), fast: true, quiet: true },
        None,
    );
    let addr = serve_tcp(shared.clone(), "127.0.0.1:0").unwrap();
    (shared, addr.to_string())
}

struct Client {
    w: TcpStream,
    r: BufReader<TcpStream>,
}

impl Client {
    fn connect(addr: &str) -> Self {
        let w = TcpStream::connect(addr).unwrap();
        let r = BufReader::new(w.try_clone().unwrap());
        r.get_ref().set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        Self { w, r }
    }

    fn send(&mut self, s: &str) {
        self.w.write_all(s.as_bytes()).unwrap();
    }

    fn line(&mut self) -> String {
        let mut s = String::new();
        self.r.read_line(&mut s).unwrap();
        s
    }

    fn ask(&mut self, req: &str) -> String {
        self.send(&format!("\r\n{req}\r\n"));
        self.line()
    }
}

#[test]
fn typical_client_session() {
    let (_s, addr) = start();
    let mut c = Client::connect(&addr);
    assert_eq!(c.ask("%R1Q,0:"), "%R1P,0,0:0\r\n");
    assert_eq!(c.ask("%R1Q,5004:"), "%R1P,0,0:0,\"TS20\"\r\n");
    assert_eq!(c.ask("%R1Q,5003:"), "%R1P,0,0:0,1000000\r\n");
    assert_eq!(c.ask("%R1Q,5034:"), "%R1P,0,0:0,11,0,0\r\n");
    // Prism set-up, read back.
    for (req, want) in [
        ("%R1Q,17021:0", "%R1P,0,0:0\r\n"),
        ("%R1Q,2020:2", "%R1P,0,0:0\r\n"),
        ("%R1Q,17008:0", "%R1P,0,0:0\r\n"),
        ("%R1Q,17022:", "%R1P,0,0:0,0\r\n"),
        ("%R1Q,2021:", "%R1P,0,0:0,2\r\n"),
        ("%R1Q,17031:", "%R1P,0,0:0,0,\"Leica Circ Prism\"\r\n"),
        ("%R1Q,2023:", "%R1P,0,0:0,0\r\n"),
    ] {
        assert_eq!(c.ask(req), want, "{req}");
    }
    // PowerSearch to the prism, fine adjust, measure.
    assert_eq!(c.ask("%R1Q,9051:1,0"), "%R1P,0,0:0\r\n");
    assert_eq!(c.ask("%R1Q,9037:0.349066,0.174533,0"), "%R1P,0,0:0\r\n");
    assert_eq!(c.ask("%R1Q,2008:1,1"), "%R1P,0,0:0\r\n");
    let m = c.ask("%R1Q,2108:19505,1");
    assert!(m.starts_with("%R1P,0,0:0,"), "{m}");
    let sd: f64 = m.trim_end().rsplit(',').next().unwrap().parse().unwrap();
    assert!((sd - 30.0).abs() < 0.05, "{sd}");
}

#[test]
fn trid_is_echoed_and_pipelined_requests_are_answered_in_order() {
    let (_s, addr) = start();
    let mut c = Client::connect(&addr);
    c.send("%R1Q,0,7:\r\n%R1Q,5004,8:\r\n\x00\x7fnoise\r\n%R1Q,2007:\r\n");
    assert_eq!(c.line(), "%R1P,0,7:0\r\n");
    assert_eq!(c.line(), "%R1P,0,8:0,\"TS20\"\r\n");
    assert_eq!(c.line(), "%R1P,0,0:0,1\r\n");
    // Split across writes.
    c.send("%R1Q,50");
    std::thread::sleep(Duration::from_millis(150));
    c.send("03:\r\n");
    assert_eq!(c.line(), "%R1P,0,0:0,1000000\r\n");
}

#[test]
fn two_clients_share_one_instrument() {
    let (_s, addr) = start();
    let mut a = Client::connect(&addr);
    let mut b = Client::connect(&addr);
    a.ask("%R1Q,17021:1");
    assert_eq!(b.ask("%R1Q,17022:"), "%R1P,0,0:0,1\r\n");
}

#[test]
fn drop_closes_connections_and_power_off_stops_replies() {
    let (s, addr) = start();
    let mut c = Client::connect(&addr);
    assert_eq!(c.ask("%R1Q,0:"), "%R1P,0,0:0\r\n");
    s.drop_links();
    c.send("%R1Q,0:\r\n");
    let mut buf = String::new();
    let t = std::time::Instant::now();
    let n = c.r.read_line(&mut buf).unwrap_or(0);
    assert!(t.elapsed() < Duration::from_secs(2), "close took {:?}", t.elapsed());
    assert_eq!(n, 0, "expected the connection to close, got {buf:?}");

    let mut c = Client::connect(&addr);
    assert_eq!(c.ask("%R1Q,112:0"), "%R1P,0,0:0\r\n");
    c.r.get_ref().set_read_timeout(Some(Duration::from_millis(400))).unwrap();
    c.send("%R1Q,0:\r\n");
    let mut buf = String::new();
    assert!(c.r.read_line(&mut buf).is_err(), "no reply expected while off, got {buf:?}");
    s.instrument().power_on();
    c.r.get_ref().set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    assert_eq!(c.ask("%R1Q,0:"), "%R1P,0,0:0\r\n");
}
