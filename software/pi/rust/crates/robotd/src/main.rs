//! robotd entry point. (design notes).
use std::process::ExitCode;

use robotd::{api, config, link, state::Shared};
use tracing::{error, info};

fn init_logging() {
    use tracing_subscriber::EnvFilter;
    let filter = EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info"));
    // Under systemd (JOURNAL_STREAM set) journald adds timestamps and colour is noise.
    let journald = std::env::var_os("JOURNAL_STREAM").is_some();
    let tty = std::io::IsTerminal::is_terminal(&std::io::stderr());
    let b = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr);
    if journald {
        b.with_ansi(false).without_time().init();
    } else {
        b.with_ansi(tty).init();
    }
}

fn main() -> ExitCode {
    let args = match config::parse_args(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(msg) => {
            if !msg.is_empty() {
                eprintln!("robotd: {msg}");
            }
            eprintln!("{}", config::USAGE);
            return if msg.is_empty() {
                ExitCode::SUCCESS
            } else {
                ExitCode::from(2)
            };
        }
    };
    if args.version {
        println!(
            "robotd {} (protocol v{})",
            env!("CARGO_PKG_VERSION"),
            g5_protocol::PROTO_VERSION
        );
        return ExitCode::SUCCESS;
    }
    init_logging();
    let cfg = match config::resolve(&args) {
        Ok(c) => c,
        Err(e) => {
            error!("{e:#}");
            return ExitCode::from(2);
        }
    };
    if args.print_config {
        print!("{}", toml::to_string(&cfg).unwrap_or_default());
        return ExitCode::SUCCESS;
    }
    let rt = match tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    {
        Ok(rt) => rt,
        Err(e) => {
            error!("tokio runtime: {e}");
            return ExitCode::FAILURE;
        }
    };
    match rt.block_on(run(cfg)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            error!("{e:#}");
            ExitCode::FAILURE
        }
    }
}

async fn run(cfg: config::Config) -> anyhow::Result<()> {
    info!(version = env!("CARGO_PKG_VERSION"), proto = g5_protocol::PROTO_VERSION, port = %cfg.port, api = %cfg.api_sock.display(), "robotd starting");
    let sock = cfg.api_sock.clone();
    let listener =
        api::bind(&sock).map_err(|e| anyhow::anyhow!("binding {}: {e}", sock.display()))?;
    let robot_toml = cfg.robot_toml.clone();
    let run_dir = cfg.run_dir.clone();
    let (sh, cmds) = Shared::new(cfg);
    robotd::paramsync::load(&sh, robot_toml.as_deref());
    match std::fs::create_dir_all(&run_dir) {
        Ok(()) => {
            *sh.recorder.lock().unwrap_or_else(|p| p.into_inner()) = Some(
                robotd::recorder::Recorder::new(run_dir.clone(), std::time::Instant::now()),
            );
            info!(dir = %run_dir.display(), "run recorder ready");
        }
        Err(e) => tracing::warn!(dir = %run_dir.display(), "run recorder off: {e}"),
    }
    let (run_tx, run_rx) = tokio::sync::mpsc::channel(16);
    let _ = sh.run_tx.set(run_tx);
    tokio::spawn(robotd::runctl::run(sh.clone(), run_rx));
    tokio::spawn(robotd::recglue::task(sh.clone()));
    tokio::spawn(robotd::recglue::idle_task(sh.clone()));
    tokio::spawn(api::serve(listener, sh.clone()));
    let link = tokio::spawn(link::supervise(sh.clone(), cmds));

    shutdown_signal().await;
    info!("shutting down: stopping motors and servos");
    let _ = sh.cmds.try_send(g5_protocol::HostMsg::Stop);
    tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    link.abort();
    robotd::recglue::stop(&sh, "robotd stopped");
    let _ = std::fs::remove_file(&sock);
    Ok(())
}

async fn shutdown_signal() {
    use tokio::signal::unix::{SignalKind, signal};
    match signal(SignalKind::terminate()) {
        Ok(mut term) => {
            tokio::select! {
                _ = term.recv() => {}
                _ = tokio::signal::ctrl_c() => {}
            }
        }
        Err(_) => {
            let _ = tokio::signal::ctrl_c().await;
        }
    }
}
