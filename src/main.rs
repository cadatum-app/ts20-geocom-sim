//! `ts20-sim`: a Leica TS20 GeoCOM simulator for TCP (Wi-Fi), Bluetooth SPP and serial ports.

use std::io::BufRead;
use std::process::ExitCode;

use clap::Parser;
use ts20_sim::instrument::{Config, Instrument};
use ts20_sim::scene::{Scene, Walk};
use ts20_sim::server::{self, Latency, Options, Shared};

#[derive(Parser, Debug)]
#[command(
    name = "ts20-sim",
    version,
    about = "Leica TS20 GeoCOM simulator: answers GeoCOM requests like a TS20, over TCP (Wi-Fi) and serial / Bluetooth SPP ports.",
    after_help = "Examples:\n  \
        ts20-sim                          TCP on this PC only, port 1212\n  \
        ts20-sim --wifi                   TCP on every network interface, port 1212 (phones and tablets on your Wi-Fi)\n  \
        ts20-sim --serial COM5            a serial port: the PC's incoming Bluetooth port, a virtual pair, or a USB cable\n  \
        ts20-sim --serial /dev/rfcomm0    Linux Bluetooth SPP (see README)\n  \
        ts20-sim --wifi --serial COM5     both at once, one shared instrument\n\n\
        Type `help` while it runs for console commands (move the prism, hide it, drop the link, power off)."
)]
struct Cli {
    /// Listen for GeoCOM over TCP on this address, e.g. 127.0.0.1:1212 or 0.0.0.0:1212. A bare
    /// port number means this PC only. Repeatable.
    #[arg(long, value_name = "ADDR")]
    tcp: Vec<String>,
    /// Shortcut for --tcp 0.0.0.0:1212, the TS20's GeoCOM port on Wi-Fi.
    #[arg(long)]
    wifi: bool,
    /// Serve a serial port: COM5, /dev/rfcomm0, /dev/ttyUSB0 ... Repeatable.
    #[arg(long, value_name = "PORT")]
    serial: Vec<String>,
    /// Baud rate for serial ports (no effect over Bluetooth, but must match the client).
    #[arg(long, default_value_t = 115_200)]
    baud: u32,
    /// List the serial ports on this computer and exit.
    #[arg(long)]
    list_ports: bool,

    /// Instrument name (CSV_GetInstrumentName).
    #[arg(long, default_value = "TS20")]
    name: String,
    /// Instrument serial number (CSV_GetInstrumentNo).
    #[arg(long, default_value_t = 1_000_000)]
    serial_number: i64,
    /// Firmware version reported by CSV_GetSWVersion, as release.version.subversion.
    #[arg(long, default_value = "11.0.0")]
    firmware: String,
    /// Licence property reported as installed by CSV_CheckProperty (repeatable). Default: 25.
    #[arg(long = "licence", value_name = "N")]
    licences: Vec<i64>,

    /// Prism position as east,north,up in metres from the ground mark under the instrument.
    #[arg(long, default_value = "18,24,1.5", allow_hyphen_values = true)]
    prism: String,
    /// Height of the instrument's tilting axis above the ground mark (m).
    #[arg(long, default_value_t = 1.6)]
    instrument_height: f64,
    /// Radius of the wall ring that the reflectorless EDM hits (m).
    #[arg(long, default_value_t = 60.0)]
    wall: f64,
    /// The rod person moves from the start: `circle:<m/s>` (around the instrument at constant
    /// range) or `roam:<m/s>` (stake-out style: walk to a point, stand 8 to 30 s, walk on).
    #[arg(long, value_name = "MODE")]
    walk: Option<String>,
    /// Block the line of sight periodically: `<every s>,<for s>`, e.g. 300,5 (a 5 s obstruction
    /// every 5 minutes). Lock is lost, as on a TS20, and is not regained by itself.
    #[arg(long, value_name = "EVERY,FOR")]
    blink: Option<String>,
    /// Print traffic totals (requests, bytes each way) every this many seconds; 0 = never.
    #[arg(long, default_value_t = 0, value_name = "SECONDS")]
    stats_every: u64,
    /// Battery charge at start (%).
    #[arg(long, default_value_t = 100.0)]
    battery: f64,
    /// Random seed (noise, start-up orientation).
    #[arg(long, default_value_t = 1)]
    seed: u64,

    /// Link latency: `real` (typical TS20 Bluetooth response times) or a fixed number of ms.
    #[arg(long, default_value = "real")]
    latency: String,
    /// No delays at all (motion, EDM and latency are instantaneous). For automated tests.
    #[arg(long)]
    fast: bool,
    /// Append every request and reply to this JSON-lines file.
    #[arg(long, value_name = "FILE")]
    log: Option<std::path::PathBuf>,
    /// Do not print each request and reply.
    #[arg(long)]
    quiet: bool,
}

fn parse_triplet(s: &str) -> Result<[f64; 3], String> {
    let v: Vec<f64> =
        s.split(',').map(|x| x.trim().parse::<f64>().map_err(|_| format!("not a number: {x:?}"))).collect::<Result<_, _>>()?;
    v.try_into().map_err(|_| format!("expected three numbers separated by commas, got {s:?}"))
}

fn parse_walk(s: &str) -> Result<Walk, String> {
    let bad = || format!("--walk takes circle:<m/s> or roam:<m/s>, got {s:?}");
    let (mode, v) = s.split_once(':').ok_or_else(bad)?;
    let v: f64 = v.trim().parse().map_err(|_| bad())?;
    match mode.trim() {
        "circle" => Ok(Walk::Circle { speed: v }),
        "roam" if v > 0.0 => Ok(Walk::Roam { speed: v }),
        _ => Err(bad()),
    }
}

fn parse_blink(s: &str) -> Result<(f64, f64), String> {
    let bad = || format!("--blink takes <every s>,<for s> with for < every, got {s:?}");
    let (a, b) = s.split_once(',').ok_or_else(bad)?;
    let (every, dur): (f64, f64) = (a.trim().parse().map_err(|_| bad())?, b.trim().parse().map_err(|_| bad())?);
    if every > 0.0 && dur > 0.0 && dur < every {
        Ok((every, dur))
    } else {
        Err(bad())
    }
}

fn run() -> Result<(), String> {
    let cli = Cli::parse();
    if cli.list_ports {
        let ports = serialport::available_ports().map_err(|e| e.to_string())?;
        if ports.is_empty() {
            println!("no serial ports found");
        }
        let kinds = port_kinds();
        for p in ports {
            let kind = kinds.iter().find(|(n, _)| n.eq_ignore_ascii_case(&p.port_name)).map(|(_, k)| k.clone());
            println!("{:<16} {}", p.port_name, kind.unwrap_or_else(|| format!("{:?}", p.port_type)));
        }
        if cfg!(windows) {
            println!(
                "
For Bluetooth, serve the INCOMING port (Bluetooth settings > More Bluetooth options > COM Ports)."
            );
        }
        return Ok(());
    }

    let fw: Vec<i64> = cli
        .firmware
        .split('.')
        .map(|x| x.parse::<i64>().map_err(|_| format!("bad --firmware {:?}", cli.firmware)))
        .collect::<Result<_, _>>()?;
    let [a, b, c]: [i64; 3] = fw.try_into().map_err(|_| "--firmware needs release.version.subversion, e.g. 11.0.0".to_string())?;
    let cfg = Config {
        name: cli.name.clone(),
        serial: cli.serial_number,
        firmware: (a, b, c),
        licences: if cli.licences.is_empty() { vec![25] } else { cli.licences.clone() },
        seed: cli.seed,
        battery: cli.battery.clamp(0.0, 100.0),
        ..Config::default()
    };
    let mut scene = Scene::default();
    scene.instrument_height = cli.instrument_height;
    scene.wall_radius = cli.wall;
    scene.set_prism(parse_triplet(&cli.prism)?);
    scene.seed = cli.seed;
    if let Some(w) = &cli.walk {
        scene.set_walk(parse_walk(w)?, 0.0);
    }
    if let Some(b) = &cli.blink {
        scene.blink = Some(parse_blink(b)?);
    }
    let latency = match cli.latency.as_str() {
        "real" => Latency::Real,
        ms => Latency::Fixed(ms.parse::<f64>().map_err(|_| format!("--latency must be `real` or a number of ms, got {ms:?}"))?),
    };
    let log = match &cli.log {
        Some(p) => Some(std::fs::OpenOptions::new().create(true).append(true).open(p).map_err(|e| format!("{}: {e}", p.display()))?),
        None => None,
    };
    let shared = Shared::new(Instrument::new(cfg, scene), Options { latency, fast: cli.fast, quiet: cli.quiet }, log);

    let mut tcp = cli.tcp.clone();
    if cli.wifi {
        tcp.push("0.0.0.0:1212".into());
    }
    if tcp.is_empty() && cli.serial.is_empty() {
        tcp.push("127.0.0.1:1212".into());
    }
    println!(
        "ts20-sim {}: simulated Leica TS20 \"{}\", serial {}, firmware {}",
        env!("CARGO_PKG_VERSION"),
        cli.name,
        cli.serial_number,
        cli.firmware
    );
    for addr in &tcp {
        let addr = if addr.parse::<u16>().is_ok() { format!("127.0.0.1:{addr}") } else { addr.clone() };
        let bound = server::serve_tcp(shared.clone(), &addr).map_err(|e| format!("TCP {addr}: {e}"))?;
        println!("  GeoCOM over TCP on {bound}{}", if bound.ip().is_unspecified() { "  (all network interfaces)" } else { "" });
    }
    let kinds = port_kinds();
    for port in &cli.serial {
        println!("  GeoCOM on serial port {port} at {} baud, 8N1", cli.baud);
        if kinds.iter().any(|(n, k)| n.eq_ignore_ascii_case(port) && k.starts_with("Bluetooth")) {
            println!("    {port} is a Bluetooth port. Use the INCOMING port, so phones and tablets connect to this PC.");
            println!("    An OUTGOING port would connect this PC to a paired device instead.");
        }
        server::serve_serial(shared.clone(), port.clone(), cli.baud);
    }
    println!(
        "  Timing: {}. Type `help` for console commands, `quit` to stop.",
        if cli.fast { "fast (no delays)".into() } else { format!("realistic, latency {}", cli.latency) }
    );
    if cli.stats_every > 0 {
        let (shared, every) = (shared.clone(), cli.stats_every);
        std::thread::spawn(move || loop {
            std::thread::sleep(std::time::Duration::from_secs(every));
            shared.event(&format!("stats: {}", shared.stats_text()));
        });
    }
    console(&shared);
    Ok(())
}

/// Port name and a description of its driver (Windows: from the SERIALCOMM device map).
fn port_kinds() -> Vec<(String, String)> {
    if !cfg!(windows) {
        return Vec::new();
    }
    let Ok(out) = std::process::Command::new("reg").args(["query", r"HKLM\HARDWARE\DEVICEMAP\SERIALCOMM"]).output() else {
        return Vec::new();
    };
    String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| {
            let f: Vec<&str> = l.split_whitespace().collect();
            let (dev, name) = (f.first()?, f.last()?);
            if f.len() < 3 || !name.to_ascii_uppercase().starts_with("COM") {
                return None;
            }
            let d = dev.to_ascii_lowercase();
            let kind = if d.contains("bthmodem") {
                "Bluetooth SPP (check its direction in Bluetooth settings)"
            } else if d.contains("com0com") {
                "com0com virtual null-modem port"
            } else if d.contains("usb") || d.contains("vcp") || d.contains("silabser") || d.contains("ch34") {
                "USB serial"
            } else if d.contains("serial") {
                "built-in serial port"
            } else {
                "serial port"
            };
            Some((name.to_string(), format!("{kind}  [{dev}]")))
        })
        .collect()
}

const HELP: &str = "\
Console commands:
  status                     instrument state and where the prism is
  prism <E> <N> <U>          move the prism (metres from the ground mark under the instrument)
  prism polar <gon> <m> [dU] place the prism by bearing (gon, from north) and horizontal distance
  walk <m/s> | walk off      the rod person walks a circle around the instrument (lock follows)
  roam <m/s>                 the rod person stakes out: walks to a point, stands 8-30 s, walks on
  hide | show                block or clear the line of sight to the prism
  blink <every s> <for s>    block the line of sight for <for> s every <every> s; `blink off` stops
  stats                      traffic since start: requests, bytes each way, connections
  wall <m>                   radius of the wall ring that reflectorless measurements hit
  battery <percent>          set the battery charge
  drop                       drop every connection now (radio link lost); serial ports reopen
  off | on                   switch the instrument off (no replies) or on (settings reset)
  quit                       stop the simulator";

fn console(shared: &Shared) {
    let stdin = std::io::stdin();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        let w: Vec<&str> = line.trim_start_matches('\u{feff}').split_whitespace().collect();
        let num = |i: usize| w.get(i).and_then(|x| x.parse::<f64>().ok());
        match w.as_slice() {
            [] => {}
            ["help" | "?"] => println!("{HELP}"),
            ["status" | "s"] => println!("{}", shared.instrument().status()),
            ["prism", "polar", ..] => match (num(2), num(3)) {
                (Some(gon), Some(d)) => {
                    let a = gon * std::f64::consts::PI / 200.0;
                    let mut i = shared.instrument();
                    let up = i.scene.instrument_height + num(4).unwrap_or(0.0);
                    i.set_prism([d * a.sin(), d * a.cos(), up]);
                    println!("{}", i.status());
                }
                _ => println!("usage: prism polar <bearing gon> <horizontal m> [height difference m]"),
            },
            ["prism", ..] => match (num(1), num(2), num(3)) {
                (Some(e), Some(n), Some(u)) => {
                    let mut i = shared.instrument();
                    i.set_prism([e, n, u]);
                    println!("{}", i.status());
                }
                _ => println!("usage: prism <E> <N> <U>"),
            },
            ["walk", "off" | "stop"] => shared.instrument().set_walk(Walk::Still),
            ["walk", _] => match num(1) {
                Some(v) => shared.instrument().set_walk(Walk::Circle { speed: v }),
                None => println!("usage: walk <m/s> | walk off"),
            },
            ["roam", _] => match num(1) {
                Some(v) if v > 0.0 => shared.instrument().set_walk(Walk::Roam { speed: v }),
                _ => println!("usage: roam <m/s>"),
            },
            ["blink", "off"] => shared.instrument().scene.blink = None,
            ["blink", a, b] => match parse_blink(&format!("{a},{b}")) {
                Ok(v) => shared.instrument().scene.blink = Some(v),
                Err(e) => println!("{e}"),
            },
            ["stats"] => println!("{}", shared.stats_text()),
            ["hide"] => {
                shared.instrument().scene.prism_visible = false;
                println!("line of sight to the prism blocked");
            }
            ["show"] => {
                shared.instrument().scene.prism_visible = true;
                println!("line of sight to the prism clear");
            }
            ["wall", _] => match num(1) {
                Some(r) if r > 1.0 => shared.instrument().scene.wall_radius = r,
                _ => println!("usage: wall <radius m>"),
            },
            ["battery", _] => match num(1) {
                Some(p) => shared.instrument().battery = p.clamp(0.0, 100.0),
                None => println!("usage: battery <percent>"),
            },
            ["drop"] => {
                shared.drop_links();
                shared.event("console: dropping every link");
            }
            ["off"] => {
                shared.instrument().power_off();
                shared.event("console: instrument switched off");
            }
            ["on"] => {
                shared.instrument().power_on();
                shared.event("console: instrument switched on");
            }
            ["quit" | "exit" | "q"] => return,
            _ => println!("unknown command; type `help`"),
        }
    }
    // stdin closed without `quit` (running as a service or in the background): keep serving.
    loop {
        std::thread::park();
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ts20-sim: {e}");
            ExitCode::FAILURE
        }
    }
}
