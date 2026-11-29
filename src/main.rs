mod doric;
mod tui;
mod visca;

use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::Duration;

use anyhow::Result;
use clap::{Parser, Subcommand, ValueEnum};
use tracing::info;

use crate::doric::{CallLed, DoricClient};
use crate::visca::{ViscaBridge, ViscaRanges};

#[derive(Parser)]
#[command(
    name = "cisco-p60-bridge",
    version,
    about = "Cisco Precision 60 (TTC8-07) VISCA-TCP/IP bridge, CLI, and interactive TUI over native DORIC"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Run a VISCA-TCP (and optional VISCA-over-IP UDP) bridge to a Cisco Precision 60 camera.
    Bridge {
        /// Camera IP or host[:port] (default port 13496).
        camera: String,
        /// TCP listen address for raw VISCA and 8-byte VISCA-over-IP over TCP.
        #[arg(long, default_value = "127.0.0.1:5678")]
        listen: SocketAddr,
        /// Optional UDP listen address for Sony VISCA-over-IP (e.g. 127.0.0.1:52381).
        #[arg(long)]
        udp: Option<SocketAddr>,
        /// JSON file to persist VISCA memory presets across restarts.
        #[arg(long)]
        presets: Option<PathBuf>,
        /// Max DORIC ramp speed (1..=15).
        #[arg(long, default_value_t = 15)]
        max_speed: i64,
        /// VISCA signed pan limit mapped onto camera pan range (default ±2448).
        #[arg(long, default_value_t = 2448)]
        visca_pan_max: i16,
        /// VISCA signed tilt limit mapped onto camera tilt range (default ±1200).
        #[arg(long, default_value_t = 1200)]
        visca_tilt_max: i16,
    },

    /// Interactive terminal TUI to steer the camera directly with keyboard controls.
    Tui {
        /// Camera IP or host[:port] (default port 13496).
        camera: String,
        /// Optional JSON file to persist presets 1..9.
        #[arg(long)]
        presets: Option<PathBuf>,
    },

    /// Query camera capabilities, status, and current position as JSON.
    Status {
        camera: String,
    },

    /// Move to an absolute normalised position: pan (-1..1, +right), tilt (-1..1, +up), zoom (0..1).
    Goto {
        camera: String,
        #[arg(long, allow_hyphen_values = true)]
        pan: Option<f64>,
        #[arg(long, allow_hyphen_values = true)]
        tilt: Option<f64>,
        #[arg(long)]
        zoom: Option<f64>,
        /// Wait this many seconds before querying final position.
        #[arg(long, default_value_t = 1.0)]
        wait: f64,
    },

    /// Continuous pan/tilt/zoom drive for a fixed duration, then stop cleanly.
    Drive {
        camera: String,
        /// Pan direction: -1 (left), 0 (stop), 1 (right).
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        pan: i8,
        /// Tilt direction: -1 (down), 0 (stop), 1 (up).
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        tilt: i8,
        /// Zoom direction: -1 (out), 0 (stop), 1 (in).
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        zoom: i8,
        /// Speed 1..=15.
        #[arg(long, default_value_t = 6)]
        speed: i64,
        /// Duration in seconds.
        #[arg(long, default_value_t = 1.0)]
        seconds: f64,
    },

    /// Center pan/tilt (and optionally reset zoom to wide).
    Home {
        camera: String,
        /// Also reset zoom to full wide angle.
        #[arg(long)]
        zoom_wide: bool,
    },

    /// Trigger one-push autofocus.
    Autofocus {
        camera: String,
    },

    /// Clear camera on-screen display overlays.
    OsdClear {
        camera: String,
    },

    /// Set the front call LED state (on, off, blink).
    Led {
        camera: String,
        #[arg(value_enum)]
        state: LedArg,
    },

    /// Turn camera power on or standby.
    Power {
        camera: String,
        #[arg(value_enum)]
        state: PowerArg,
    },

    /// Reboot the camera remotely over DORIC.
    Reboot {
        camera: String,
    },

    /// Discover unpaired Cisco cameras on the local LAN via IPv6 NOD multicast (ff02::1:13491).
    Discover {
        #[arg(long, default_value_t = 2.0)]
        timeout: f64,
    },
}

#[derive(Clone, Copy, ValueEnum)]
enum LedArg {
    On,
    Off,
    Blink,
}

#[derive(Clone, Copy, ValueEnum)]
enum PowerArg {
    On,
    Off,
}

#[tokio::main]
async fn main() -> Result<()> {
    let cli = Cli::parse();

    // Avoid noisy logs over the TUI screen.
    if !matches!(cli.cmd, Command::Tui { .. }) {
        tracing_subscriber::fmt()
            .with_env_filter(tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()))
            .with_target(false)
            .init();
    }

    match cli.cmd {
        Command::Bridge {
            camera,
            listen,
            udp,
            presets,
            max_speed,
            visca_pan_max,
            visca_tilt_max,
        } => {
            let cam = DoricClient::connect(&camera).await?;
            let st = cam.state().await;
            info!(
                "Connected to {} ({}; pan {}..{}, tilt {}..{}, zoom {}..{})",
                st.target,
                st.model.as_deref().or(st.caps.software_id.as_deref()).unwrap_or("Precision 60"),
                st.caps.pan.min,
                st.caps.pan.max,
                st.caps.tilt.min,
                st.caps.tilt.max,
                st.caps.zoom.min,
                st.caps.zoom.max,
            );
            let ranges = ViscaRanges {
                pan_max: visca_pan_max,
                tilt_max: visca_tilt_max,
                max_speed: max_speed.clamp(1, 15),
                ..Default::default()
            };
            let bridge = ViscaBridge::new(cam.clone(), ranges, presets);

            let tcp_task = tokio::spawn(visca::serve_tcp(listen, bridge.clone()));
            let udp_task = udp.map(|u| tokio::spawn(visca::serve_udp(u, bridge.clone())));

            tokio::select! {
                _ = tokio::signal::ctrl_c() => {
                    info!("Shutting down cleanly...");
                }
                res = tcp_task => {
                    if let Ok(Err(e)) = res {
                        return Err(e);
                    }
                }
            }
            if let Some(u) = udp_task {
                u.abort();
            }
            let _ = cam.stop_all().await;
            cam.close().await;
        }

        Command::Tui { camera, presets } => {
            let cam = DoricClient::connect(&camera).await?;
            let res = tui::run(cam.clone(), presets).await;
            cam.close().await;
            res?;
        }

        Command::Status { camera } => {
            let cam = DoricClient::connect(&camera).await?;
            let st = cam.state().await;
            println!("{}", serde_json::to_string_pretty(&st)?);
            cam.close().await;
        }

        Command::Goto { camera, pan, tilt, zoom, wait } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.goto_norm(pan, tilt, zoom).await?;
            if wait > 0.0 {
                tokio::time::sleep(Duration::from_secs_f64(wait)).await;
            }
            let _ = cam.refresh_position().await;
            println!("{}", serde_json::to_string_pretty(&cam.state().await)?);
            cam.close().await;
        }

        Command::Drive { camera, pan, tilt, zoom, speed, seconds } => {
            let cam = DoricClient::connect(&camera).await?;
            if pan != 0 || tilt != 0 {
                cam.drive_pt(pan, tilt, speed, speed).await?;
            }
            if zoom != 0 {
                cam.drive_zoom(zoom, speed).await?;
            }
            tokio::time::sleep(Duration::from_secs_f64(seconds.max(0.0))).await;
            cam.stop_all().await?;
            tokio::time::sleep(Duration::from_millis(200)).await;
            let _ = cam.refresh_position().await;
            println!("{}", serde_json::to_string_pretty(&cam.state().await)?);
            cam.close().await;
        }

        Command::Home { camera, zoom_wide } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.home(zoom_wide).await?;
            tokio::time::sleep(Duration::from_secs(1)).await;
            let _ = cam.refresh_position().await;
            println!("{}", serde_json::to_string_pretty(&cam.state().await)?);
            cam.close().await;
        }

        Command::Autofocus { camera } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.focus_auto().await?;
            cam.close().await;
        }

        Command::OsdClear { camera } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.osd_clear().await?;
            cam.close().await;
        }

        Command::Led { camera, state } => {
            let cam = DoricClient::connect(&camera).await?;
            let led = match state {
                LedArg::On => CallLed::On,
                LedArg::Off => CallLed::Off,
                LedArg::Blink => CallLed::Blink,
            };
            cam.set_call_led(led).await?;
            cam.close().await;
        }

        Command::Power { camera, state } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.power(matches!(state, PowerArg::On)).await?;
            cam.close().await;
        }

        Command::Reboot { camera } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.reboot().await?;
            cam.close().await;
            info!("Reboot command sent.");
        }

        Command::Discover { timeout } => {
            let found = doric::discover_nod(Duration::from_secs_f64(timeout.max(0.5))).await?;
            println!("{}", serde_json::to_string_pretty(&found)?);
        }
    }

    Ok(())
}
