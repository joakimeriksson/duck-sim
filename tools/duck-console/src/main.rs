//! `duck-console ROBOT_IP`: the setup code on stdin, then the `ws://` URL of an authenticated
//! tunnel to the robot's signalling on stdout, served until killed.
//!
//! The tunnel is duckctl's own (`console.rs`, `program_tunnel`, and `setup_code.rs`, compiled here
//! unchanged from Pollen's checkout): the Noise handshake keyed by the setup code, to the robot's
//! `duck-gateway` on port 9443. duckctl's `open` finds a robot over Bluetooth first; an emulated
//! duck's Bluetooth is inside the emulator, so duck-sim names the address (the emulator forwards
//! 127.0.0.1:9443 to the duck) and serves the console page itself, relaying its signalling here.
#![allow(dead_code)]

#[path = "../../../upstream/microduck/duckctl/src/console.rs"]
mod console;
#[path = "../../../upstream/microduck/duckctl/src/setup_code.rs"]
mod setup_code;

/// What `setup_code::lookup` asks of duckctl's crate root (unused here: the code is given).
pub fn answers_to(reported: &str, name: &str) -> bool {
    reported == name
}

#[tokio::main]
async fn main() -> std::process::ExitCode {
    let Some(robot) = std::env::args().nth(1).and_then(|a| a.parse::<std::net::IpAddr>().ok()) else {
        eprintln!("usage: duck-console ROBOT_IP   (the setup code md1:<name>:<key> on stdin)");
        return std::process::ExitCode::from(2);
    };
    let mut line = String::new();
    if std::io::stdin().read_line(&mut line).is_err() {
        eprintln!("duck-console: no setup code on stdin");
        return std::process::ExitCode::from(2);
    }
    let code = match setup_code::SetupCode::parse(&line) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("duck-console: {e}");
            return std::process::ExitCode::from(2);
        }
    };
    let (url, serve) = match console::program_tunnel(robot, code).await {
        Ok(v) => v,
        Err(e) => {
            eprintln!("duck-console: the robot's gateway at {robot}:9443: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    println!("{url}");
    use std::io::Write;
    let _ = std::io::stdout().flush();
    if let Err(e) = serve.await {
        eprintln!("duck-console: {e}");
        return std::process::ExitCode::FAILURE;
    }
    std::process::ExitCode::SUCCESS
}
