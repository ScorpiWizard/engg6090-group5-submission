//! robotd settings: built-in defaults, then an optional TOML file, then command-line flags.
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

pub const DEFAULT_CONFIG: &str = "/etc/robotd.toml";

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    /// Serial device of the ESP32 (udev symlink, the team interface spec).
    pub port: String,
    pub baud: u32,
    /// Heartbeat period; the ESP32 watchdog trips after 500 ms without a frame.
    pub heartbeat_ms: u64,
    /// No frame from the ESP32 for this long -> link reported "silent".
    pub silent_ms: u64,
    /// Re-send Hello this often until the ESP32 answers with a matching version.
    pub hello_retry_ms: u64,
    /// Reopen backoff after the port fails or is missing (doubles up to the max).
    pub reopen_min_ms: u64,
    pub reopen_max_ms: u64,
    /// Local API socket (newline-delimited JSON).
    pub api_sock: PathBuf,
    /// A motor command from the API expires after this long unless repeated (deadman).
    pub motor_timeout_ms: u64,
    /// How to reach the ESP32: "serial" (use `port`) or "tcp:HOST:PORT" (simulator / fake ESP32).
    pub link: String,
    /// robot.toml (calibration + gains + run settings). None = search: /opt/g5/config/robot.toml,
    /// $G5_ROBOT_TOML, then the repo's config/robot.toml next to the binary or the working dir.
    pub robot_toml: Option<PathBuf>,
    /// route.toml. None = next to robot.toml.
    pub route_toml: Option<PathBuf>,
    /// Run recordings go here (env G5_RUN_DIR overrides the default).
    pub run_dir: PathBuf,
    /// Legs and Drive need every ESP32 param acked first (status params_ok).
    pub require_params: bool,
    /// Wait this long for all SetParam acks after a Hello.
    pub params_ack_timeout_ms: u64,
    /// Drive ttl sent to the ESP32 (the client repeats at ~10 Hz).
    pub drive_ttl_ms: u16,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            port: "/dev/esp32".into(),
            baud: g5_protocol::BAUD,
            heartbeat_ms: g5_protocol::HEARTBEAT_MS as u64,
            silent_ms: 1000,
            hello_retry_ms: 1000,
            reopen_min_ms: 200,
            reopen_max_ms: 2000,
            api_sock: "/run/robotd/api.sock".into(),
            motor_timeout_ms: 500,
            link: "serial".into(),
            robot_toml: None,
            route_toml: None,
            run_dir: std::env::var_os("G5_RUN_DIR")
                .filter(|s| !s.is_empty())
                .map(PathBuf::from)
                .unwrap_or_else(|| "/var/lib/g5/runs".into()),
            require_params: true,
            params_ack_timeout_ms: 3000,
            drive_ttl_ms: 300,
        }
    }
}

impl Config {
    pub fn from_toml(text: &str) -> anyhow::Result<Self> {
        Ok(toml::from_str(text)?)
    }

    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| anyhow::anyhow!("reading {}: {e}", path.display()))?;
        Self::from_toml(&text).map_err(|e| anyhow::anyhow!("parsing {}: {e}", path.display()))
    }
}

/// Parsed command line.
#[derive(Debug, Default)]
pub struct Args {
    pub config: Option<PathBuf>,
    pub port: Option<String>,
    pub api_sock: Option<PathBuf>,
    pub link: Option<String>,
    pub robot_toml: Option<PathBuf>,
    pub route_toml: Option<PathBuf>,
    pub run_dir: Option<PathBuf>,
    pub print_config: bool,
    pub version: bool,
}

pub const USAGE: &str =
    "usage: robotd [--config FILE] [--port DEV] [--link serial|tcp:HOST:PORT] [--robot FILE] [--route FILE]
              [--run-dir DIR] [--api-sock PATH] [--print-config] [--version]
  --config FILE    robotd settings TOML (default /etc/robotd.toml if it exists)
  --port DEV       serial device (default /dev/esp32)
  --link L         serial (default) or tcp:HOST:PORT (simulator, e.g. tcp:127.0.0.1:7878)
  --robot FILE     robot.toml (default /opt/g5/config/robot.toml, else the repo's config/)
  --route FILE     route.toml (default next to robot.toml)
  --run-dir DIR    run recordings (default /var/lib/g5/runs, env G5_RUN_DIR)
  --api-sock PATH  local API socket (default /run/robotd/api.sock)
  --print-config   print the effective settings as TOML and exit
Log level: RUST_LOG (default info), e.g. RUST_LOG=robotd=debug";

pub fn parse_args(mut it: impl Iterator<Item = String>) -> Result<Args, String> {
    let mut a = Args::default();
    while let Some(arg) = it.next() {
        let mut val = |name: &str| it.next().ok_or_else(|| format!("{name} needs a value"));
        match arg.as_str() {
            "--config" => a.config = Some(val("--config")?.into()),
            "--port" => a.port = Some(val("--port")?),
            "--api-sock" => a.api_sock = Some(val("--api-sock")?.into()),
            "--link" => a.link = Some(val("--link")?),
            "--robot" | "--robot-toml" => a.robot_toml = Some(val("--robot")?.into()),
            "--route" => a.route_toml = Some(val("--route")?.into()),
            "--run-dir" => a.run_dir = Some(val("--run-dir")?.into()),
            "--print-config" => a.print_config = true,
            "--version" | "-V" => a.version = true,
            "--help" | "-h" => return Err(String::new()),
            other => return Err(format!("unknown argument: {other}")),
        }
    }
    Ok(a)
}

/// Defaults <- file (explicit, or /etc/robotd.toml when present) <- flags.
pub fn resolve(args: &Args) -> anyhow::Result<Config> {
    let mut cfg = match &args.config {
        Some(p) => Config::load(p)?,
        None if Path::new(DEFAULT_CONFIG).exists() => Config::load(Path::new(DEFAULT_CONFIG))?,
        None => Config::default(),
    };
    if let Some(p) = &args.port {
        cfg.port = p.clone();
    }
    if let Some(s) = &args.api_sock {
        cfg.api_sock = s.clone();
    }
    if let Some(l) = &args.link {
        cfg.link = l.clone();
    }
    if let Some(p) = &args.robot_toml {
        cfg.robot_toml = Some(p.clone());
    }
    if let Some(p) = &args.route_toml {
        cfg.route_toml = Some(p.clone());
    }
    if let Some(d) = &args.run_dir {
        cfg.run_dir = d.clone();
    }
    LinkSpec::parse(&cfg.link).map_err(|e| anyhow::anyhow!(e))?;
    Ok(cfg)
}

/// Where the ESP32 is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LinkSpec {
    Serial,
    Tcp(String),
}

impl LinkSpec {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "" | "serial" => Ok(LinkSpec::Serial),
            t if t.starts_with("tcp:") => {
                let addr = &t[4..];
                match addr.rsplit_once(':') {
                    Some((h, p)) if !h.is_empty() && p.parse::<u16>().is_ok() => {
                        Ok(LinkSpec::Tcp(addr.to_string()))
                    }
                    _ => Err(format!("link {s:?}: want tcp:HOST:PORT")),
                }
            }
            other => Err(format!(
                "link must be serial or tcp:HOST:PORT, not {other:?}"
            )),
        }
    }
}

/// robot.toml search order: explicit path, /opt/g5/config/robot.toml, $G5_ROBOT_TOML, the repo's
/// config/robot.toml (found from the binary's location or the working directory).
pub fn robot_toml_candidates(explicit: Option<&Path>) -> Vec<PathBuf> {
    if let Some(p) = explicit {
        return vec![p.to_path_buf()];
    }
    let mut c = vec![PathBuf::from("/opt/g5/config/robot.toml")];
    if let Some(e) = std::env::var_os("G5_ROBOT_TOML") {
        c.push(e.into());
    }
    let mut roots: Vec<PathBuf> = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        roots.extend(exe.ancestors().skip(1).map(Path::to_path_buf));
    }
    if let Ok(cwd) = std::env::current_dir() {
        roots.extend(cwd.ancestors().map(Path::to_path_buf));
    }
    for r in roots {
        c.push(r.join("config/robot.toml"));
    }
    c
}

/// First existing robot.toml (see [robot_toml_candidates]).
pub fn find_robot_toml(explicit: Option<&Path>) -> Option<PathBuf> {
    robot_toml_candidates(explicit)
        .into_iter()
        .find(|p| p.is_file())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn partial_toml_keeps_defaults() {
        let c = Config::from_toml("port = \"/dev/ttyACM0\"\nheartbeat_ms = 50\n").unwrap();
        assert_eq!(c.port, "/dev/ttyACM0");
        assert_eq!(c.heartbeat_ms, 50);
        assert_eq!(c.baud, 921_600);
    }

    #[test]
    fn unknown_keys_are_errors() {
        assert!(Config::from_toml("prot = \"x\"").is_err());
    }

    #[test]
    fn flags_override() {
        let a = parse_args(
            ["--port", "/dev/x", "--api-sock", "/tmp/a.sock"]
                .map(String::from)
                .into_iter(),
        )
        .unwrap();
        let mut c = Config::default();
        if let Some(p) = &a.port {
            c.port = p.clone();
        }
        assert_eq!(c.port, "/dev/x");
        assert_eq!(a.api_sock.unwrap(), PathBuf::from("/tmp/a.sock"));
        assert!(parse_args(["--bogus".to_string()].into_iter()).is_err());
        assert!(parse_args(["--port".to_string()].into_iter()).is_err());
    }

    #[test]
    fn link_spec() {
        assert_eq!(LinkSpec::parse("serial"), Ok(LinkSpec::Serial));
        assert_eq!(
            LinkSpec::parse("tcp:127.0.0.1:7878"),
            Ok(LinkSpec::Tcp("127.0.0.1:7878".into()))
        );
        assert!(LinkSpec::parse("tcp:7878").is_err());
        assert!(LinkSpec::parse("udp:x:1").is_err());
        let a = parse_args(
            ["--link", "tcp:localhost:9", "--robot", "/x/robot.toml"]
                .map(String::from)
                .into_iter(),
        )
        .unwrap();
        let c = resolve(&a).unwrap();
        assert_eq!(c.link, "tcp:localhost:9");
        assert_eq!(c.robot_toml, Some(PathBuf::from("/x/robot.toml")));
    }

    #[test]
    fn repo_robot_toml_is_found() {
        // Tests run with cwd = crates/robotd: the repo's config/robot.toml is an ancestor's child.
        let p = find_robot_toml(None).expect("config/robot.toml");
        assert!(p.ends_with("config/robot.toml"));
    }

    #[test]
    fn default_config_round_trips_as_toml() {
        let text = toml::to_string(&Config::default()).unwrap();
        assert_eq!(Config::from_toml(&text).unwrap(), Config::default());
    }
}
