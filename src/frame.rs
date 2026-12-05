//! GeoCOM ASCII framing: request parsing, reply formatting and line splitting.
//!
//! Request: `%R1Q,<RPC>[,<TrId>]:<P0>,<P1>,...` terminated by CR LF.
//! Reply:   `%R1P,<RC_COM>,<TrId>:<RC>[,<P0>,...]` terminated by CR LF.

use std::fmt::Write as _;

/// Longest request line accepted; longer lines are discarded.
pub const MAX_LINE: usize = 4096;

/// A parsed GeoCOM request.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    pub rpc: u32,
    pub trid: Option<u32>,
    pub params: Vec<String>,
}

impl Request {
    /// Parameter `i` as a float.
    pub fn f64(&self, i: usize) -> Option<f64> {
        self.params.get(i).and_then(|p| p.trim().parse::<f64>().ok()).filter(|x| x.is_finite())
    }

    /// Parameter `i` as an integer. Accepts `1.0`-style integers, booleans and `'0a'` bytes.
    pub fn i64(&self, i: usize) -> Option<i64> {
        let p = self.params.get(i)?.trim();
        if let Ok(v) = p.parse::<i64>() {
            return Some(v);
        }
        if let Some(h) = p.strip_prefix('\'').and_then(|s| s.strip_suffix('\'')) {
            return i64::from_str_radix(h, 16).ok();
        }
        match p.to_ascii_lowercase().as_str() {
            "true" => Some(1),
            "false" => Some(0),
            _ => p.parse::<f64>().ok().filter(|f| f.fract() == 0.0 && f.is_finite()).map(|f| f as i64),
        }
    }

    /// Parameter `i` as a string; surrounding quotes and escapes are removed.
    pub fn string(&self, i: usize) -> Option<String> {
        let p = self.params.get(i)?.trim();
        let inner = p.strip_prefix('"').and_then(|s| s.strip_suffix('"')).unwrap_or(p);
        let mut out = String::new();
        let mut esc = false;
        for c in inner.chars() {
            if esc {
                out.push(c);
                esc = false;
            } else if c == '\\' {
                esc = true;
            } else {
                out.push(c);
            }
        }
        Some(out)
    }
}

/// What a received line turned out to be.
#[derive(Debug, Clone, PartialEq)]
pub enum Line {
    Request(Request),
    /// Blank line (clients often send a bare CR LF before a request to clear the buffer).
    Empty,
    /// Anything else. It is not answered.
    Malformed(String),
}

/// Parses one line (without its terminator).
pub fn parse_line(raw: &[u8]) -> Line {
    let trimmed = trim(raw);
    if trimmed.is_empty() {
        return Line::Empty;
    }
    let text = String::from_utf8_lossy(trimmed).into_owned();
    // Noise may precede the request; the last `%R1Q,` starts it.
    let Some(start) = text.rfind("%R1Q,") else { return Line::Malformed(text) };
    let body = &text[start + 5..];
    let Some((head, params)) = body.split_once(':') else { return Line::Malformed(text) };
    let mut it = head.split(',');
    let Some(rpc) = it.next().and_then(|r| r.trim().parse::<u32>().ok()) else { return Line::Malformed(text) };
    let trid = match it.next() {
        None => None,
        Some(t) => match t.trim().parse::<u32>() {
            Ok(t) => Some(t),
            Err(_) => return Line::Malformed(text),
        },
    };
    if it.next().is_some() {
        return Line::Malformed(text);
    }
    Line::Request(Request { rpc, trid, params: split_params(params) })
}

fn trim(b: &[u8]) -> &[u8] {
    let s = b.iter().position(|c| !c.is_ascii_whitespace()).unwrap_or(b.len());
    let e = b.iter().rposition(|c| !c.is_ascii_whitespace()).map_or(s, |p| p + 1);
    &b[s..e]
}

/// Splits `a,"b,c",d` at commas outside quoted strings. An empty input gives no parameters.
pub fn split_params(s: &str) -> Vec<String> {
    if s.trim().is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut cur = String::new();
    let (mut quoted, mut esc) = (false, false);
    for c in s.chars() {
        match c {
            _ if esc => {
                cur.push(c);
                esc = false;
            }
            '\\' if quoted => {
                cur.push(c);
                esc = true;
            }
            '"' => {
                cur.push(c);
                quoted = !quoted;
            }
            ',' if !quoted => out.push(std::mem::take(&mut cur)),
            _ => cur.push(c),
        }
    }
    out.push(cur);
    out
}

/// Splits a byte stream into lines. CR, LF and CR LF all end a line.
#[derive(Default)]
pub struct LineBuffer {
    buf: Vec<u8>,
    overflow: bool,
}

impl LineBuffer {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut lines = Vec::new();
        for &b in bytes {
            if b == b'\n' || b == b'\r' {
                let line = std::mem::take(&mut self.buf);
                if !std::mem::take(&mut self.overflow) && !line.is_empty() {
                    lines.push(line);
                }
            } else if self.buf.len() < MAX_LINE {
                self.buf.push(b);
            } else {
                self.overflow = true;
            }
        }
        lines
    }
}

/// One reply value.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Double(f64),
    Long(i64),
    Str(String),
    /// A byte, sent as `'hh'` in hexadecimal.
    Byte(u8),
}

impl From<f64> for Value {
    fn from(v: f64) -> Self {
        Value::Double(v)
    }
}
impl From<i64> for Value {
    fn from(v: i64) -> Self {
        Value::Long(v)
    }
}
impl From<bool> for Value {
    fn from(v: bool) -> Self {
        Value::Long(i64::from(v))
    }
}
impl From<&str> for Value {
    fn from(v: &str) -> Self {
        Value::Str(v.to_owned())
    }
}
impl From<String> for Value {
    fn from(v: String) -> Self {
        Value::Str(v)
    }
}

/// A reply before formatting.
#[derive(Debug, Clone, PartialEq)]
pub struct Reply {
    pub rc_com: u32,
    pub rc: u32,
    pub values: Vec<Value>,
}

impl Reply {
    pub fn ok(values: Vec<Value>) -> Self {
        Self { rc_com: 0, rc: 0, values }
    }

    pub fn rc(rc: u32, values: Vec<Value>) -> Self {
        Self { rc_com: 0, rc, values }
    }

    /// A communication-layer error (for example an unknown RPC).
    pub fn com_error(code: u32) -> Self {
        Self { rc_com: code, rc: code, values: Vec::new() }
    }

    /// Formats the reply line, CR LF included. `precision` is the number of decimals for doubles
    /// (COM_SetDoublePrecision; 15 at power-on).
    pub fn encode(&self, trid: u32, precision: u32) -> String {
        let mut s = format!("%R1P,{},{}:{}", self.rc_com, trid, self.rc);
        for v in &self.values {
            s.push(',');
            match v {
                Value::Double(x) => s.push_str(&fmt_double(*x, precision)),
                Value::Long(x) => {
                    let _ = write!(s, "{x}");
                }
                Value::Str(x) => {
                    s.push('"');
                    for c in x.chars() {
                        if c == '"' || c == '\\' {
                            s.push('\\');
                        }
                        s.push(c);
                    }
                    s.push('"');
                }
                Value::Byte(x) => {
                    let _ = write!(s, "'{x:02x}'");
                }
            }
        }
        s.push_str("\r\n");
        s
    }
}

/// Formats a double the way the TS20 does: at most `precision` decimals and at most 16
/// significant digits, trailing zeros removed (`10.85377280043091`, `0.000000658`, `1022`).
pub fn fmt_double(x: f64, precision: u32) -> String {
    if !x.is_finite() {
        return "0".into();
    }
    let a = x.abs();
    let int_digits = if a < 1.0 { 1 } else { a.log10().floor() as i32 + 1 };
    let dec = (precision as i32).min(16 - int_digits).max(0) as usize;
    let mut s = format!("{x:.dec$}");
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
        if s.ends_with('.') {
            s.pop();
        }
    }
    if s == "-0" {
        s = "0".into();
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(s: &str) -> Request {
        match parse_line(s.as_bytes()) {
            Line::Request(r) => r,
            l => panic!("{l:?}"),
        }
    }

    #[test]
    fn parses_requests() {
        assert_eq!(req("%R1Q,0:"), Request { rpc: 0, trid: None, params: vec![] });
        assert_eq!(req("%R1Q,2108:19505,1").params, ["19505", "1"]);
        assert_eq!(req("%R1Q,5004,7:").trid, Some(7));
        assert_eq!(req("\x01junk%R1Q,2003:1").rpc, 2003);
        let r = req("%R1Q,9027:0.7532988457,1.2008823475,0,0,0");
        assert_eq!(r.f64(0), Some(0.7532988457));
        assert_eq!(r.i64(2), Some(0));
    }

    #[test]
    fn quoted_strings_keep_commas_and_escapes() {
        let r = req(r#"%R1Q,17032:"My, prism",0.0175,1,"me \"x\"""#);
        assert_eq!(r.params.len(), 4);
        assert_eq!(r.string(0).unwrap(), "My, prism");
        assert_eq!(r.string(3).unwrap(), "me \"x\"");
    }

    #[test]
    fn rejects_malformed_and_blank() {
        assert_eq!(parse_line(b""), Line::Empty);
        assert_eq!(parse_line(b"  "), Line::Empty);
        assert!(matches!(parse_line(b"%R1Q,abc:"), Line::Malformed(_)));
        assert!(matches!(parse_line(b"%R1Q,1,2,3:"), Line::Malformed(_)));
        assert!(matches!(parse_line(b"%R1Q,9028"), Line::Malformed(_)));
        assert!(matches!(parse_line(b"hello"), Line::Malformed(_)));
    }

    #[test]
    fn line_buffer_handles_split_and_merged_input() {
        let mut b = LineBuffer::default();
        assert!(b.push(b"\r\n%R1Q,20").is_empty());
        assert_eq!(b.push(b"03:1\r\n%R1Q,0:\r\n"), vec![b"%R1Q,2003:1".to_vec(), b"%R1Q,0:".to_vec()]);
        assert_eq!(b.push(b"%R1Q,0:\r"), vec![b"%R1Q,0:".to_vec()]);
    }

    #[test]
    fn line_buffer_drops_overlong_lines() {
        let mut b = LineBuffer::default();
        assert!(b.push(&vec![b'x'; MAX_LINE + 10]).is_empty());
        assert!(b.push(b"\n").is_empty());
        assert_eq!(b.push(b"%R1Q,0:\n").len(), 1);
    }

    #[test]
    fn doubles_match_real_ts20_output() {
        // Strings copied from real TS20 replies.
        assert_eq!(fmt_double(4.277425649903968, 15), "4.277425649903968");
        assert_eq!(fmt_double(10.85377280043091, 15), "10.85377280043091");
        assert_eq!(fmt_double(0.000000658, 15), "0.000000658");
        assert_eq!(fmt_double(1022.0, 15), "1022");
        assert_eq!(fmt_double(f64::from(0.0175f32), 15), "0.017500000074506");
        assert_eq!(fmt_double(f64::from(1.1920929e-7f32), 15), "0.00000011920929");
        assert_eq!(fmt_double(-0.000076564189347, 15), "-0.000076564189347");
        assert_eq!(fmt_double(-0.0, 15), "0");
        assert_eq!(fmt_double(1.23456789, 4), "1.2346");
    }

    #[test]
    fn encodes_replies() {
        assert_eq!(Reply::ok(vec![]).encode(0, 15), "%R1P,0,0:0\r\n");
        assert_eq!(Reply::ok(vec!["TS20 \"A\"".into()]).encode(3, 15), "%R1P,0,3:0,\"TS20 \\\"A\\\"\"\r\n");
        assert_eq!(Reply::rc(3, vec![0i64.into(), "".into()]).encode(0, 15), "%R1P,0,0:3,0,\"\"\r\n");
        assert_eq!(Reply::ok(vec![Value::Byte(10)]).encode(0, 15), "%R1P,0,0:0,'0a'\r\n");
        assert_eq!(Reply::com_error(3081).encode(5, 15), "%R1P,3081,5:3081\r\n");
    }
}
