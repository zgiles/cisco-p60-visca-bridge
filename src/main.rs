mod doric;
mod mcp;
mod tui;
mod visca;

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use clap::{Parser, Subcommand, ValueEnum};
use tokio::sync::Mutex;
use tracing::info;

use crate::doric::{CallLed, CameraPool, DoricClient};
use crate::visca::{PresetStore, ViscaBridge, ViscaRanges};

#[derive(Parser)]
#[command(
    name = "cisco-p60-bridge",
    version,
    about = "Cisco Precision 60 (TTC8-07) multi-camera VISCA-TCP/IP bridge, MCP server, CLI, and TUI over native DORIC"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Run a VISCA-TCP (and optional VISCA-over-IP UDP) bridge to one or more Precision 60 cameras.
    ///
    /// Cameras can be passed as `IP[:PORT]` or `NAME=IP[:PORT]`.
    /// On the main port, VISCA addresses 0x81..0x87 route to cameras 1..7 (0x88 = broadcast).
    /// Pass `--per-camera-ports` to also bind a dedicated port per camera (listen+0, listen+1, ...).
    Bridge {
        /// One or more cameras: `host[:port]` or `name=host[:port]`.
        #[arg(required = true)]
        cameras: Vec<String>,
        /// TCP listen address for raw VISCA and 8-byte VISCA-over-IP over TCP.
        #[arg(long, default_value = "127.0.0.1:5678")]
        listen: SocketAddr,
        /// Optional UDP listen address for Sony VISCA-over-IP (e.g. 127.0.0.1:52381).
        #[arg(long)]
        udp: Option<SocketAddr>,
        /// Also bind one dedicated port per camera (`listen+1..N` / `udp+1..N`) where 0x81 maps to that camera.
        #[arg(long)]
        per_camera_ports: bool,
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

    /// Interactive terminal TUI to steer one or more cameras directly with keyboard controls.
    Tui {
        /// One or more cameras: `host[:port]` or `name=host[:port]`.
        #[arg(required = true)]
        cameras: Vec<String>,
        /// Optional JSON file to persist presets 1..9.
        #[arg(long)]
        presets: Option<PathBuf>,
    },

    /// Built-in MCP (Model Context Protocol) JSON-RPC 2.0 server over stdio.
    Mcp {
        /// One or more cameras: `host[:port]` or `name=host[:port]`.
        #[arg(required = true)]
        cameras: Vec<String>,
        /// Optional JSON file to persist camera presets.
        #[arg(long)]
        presets: Option<PathBuf>,
    },

    /// Query camera capabilities, status, ISP config, and current position as JSON.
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
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        pan: i8,
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        tilt: i8,
        #[arg(long, default_value_t = 0, allow_hyphen_values = true)]
        zoom: i8,
        #[arg(long, default_value_t = 6)]
        speed: i64,
        #[arg(long, default_value_t = 1.0)]
        seconds: f64,
    },

    /// Center pan/tilt (and optionally reset zoom to wide).
    Home {
        camera: String,
        #[arg(long)]
        zoom_wide: bool,
    },

    /// Trigger one-push autofocus.
    Autofocus {
        camera: String,
    },

    /// Configure camera ISP / HDMI & SDI output settings.
    Config {
        camera: String,
        #[arg(long, value_enum)]
        flip: Option<TriModeArg>,
        #[arg(long, value_enum)]
        mirror: Option<TriModeArg>,
        #[arg(long)]
        backlight: Option<bool>,
        #[arg(long)]
        brightness_auto: Option<bool>,
        #[arg(long, allow_hyphen_values = true)]
        brightness: Option<i64>,
        #[arg(long)]
        wb_auto: Option<bool>,
        #[arg(long, allow_hyphen_values = true)]
        wb: Option<i64>,
        #[arg(long, allow_hyphen_values = true)]
        exposure: Option<i64>,
        #[arg(long)]
        gamma_auto: Option<bool>,
        #[arg(long, allow_hyphen_values = true)]
        gamma: Option<i64>,
        #[arg(long)]
        ir: Option<bool>,
        #[arg(long, value_enum)]
        plf: Option<PlfArg>,
        /// Video format enum (1=1080p30, 3=1080p60).
        #[arg(long)]
        video_format: Option<i64>,
    },

    /// Draw text or rectangles on the HDMI/SDI hardware OSD, or clear the OSD.
    Osd {
        camera: String,
        #[command(subcommand)]
        action: OsdCmd,
    },

    /// Control digital crop (hunter mode) or optical+digital zoom on HDMI/SDI output.
    Crop {
        camera: String,
        #[command(subcommand)]
        action: CropCmd,
    },

    /// Enable face detection and print detected face boxes (1920x1080 canvas).
    Faces {
        camera: String,
        #[arg(long, default_value_t = 1.5)]
        wait: f64,
    },

    /// Read the camera's live 28x15 motion grid.
    Motion {
        camera: String,
        #[arg(long, default_value_t = 1.0)]
        wait: f64,
    },

    /// Clear camera on-screen display overlays (shorthand for `osd <cam> clear`).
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

#[derive(Subcommand)]
enum OsdCmd {
    Text {
        text: String,
        #[arg(long, default_value_t = 100)]
        x: i64,
        #[arg(long, default_value_t = 100)]
        y: i64,
        #[arg(long, default_value_t = 400)]
        width: i64,
        #[arg(long, default_value_t = 80)]
        height: i64,
    },
    Square {
        #[arg(long)]
        x: i64,
        #[arg(long)]
        y: i64,
        #[arg(long)]
        width: i64,
        #[arg(long)]
        height: i64,
        #[arg(long)]
        filled: bool,
    },
    Clear,
}

#[derive(Subcommand)]
enum CropCmd {
    Enable,
    Disable,
    Set {
        #[arg(long)]
        x: i64,
        #[arg(long)]
        y: i64,
        #[arg(long)]
        width: i64,
        #[arg(long)]
        height: i64,
    },
    OpticalDigital {
        #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
        pan: f32,
        #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
        tilt: f32,
        #[arg(long, default_value_t = 1.0)]
        optical_zoom: f32,
        #[arg(long, default_value_t = 1.0)]
        digital_zoom: f32,
    },
    SpeakertrackEnable,
    SpeakertrackDisable,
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

#[derive(Clone, Copy, ValueEnum)]
enum TriModeArg {
    On,
    Off,
    Auto,
}

impl TriModeArg {
    fn to_wire(self) -> i64 {
        match self {
            TriModeArg::On => 0,
            TriModeArg::Off => 1,
            TriModeArg::Auto => 2,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum PlfArg {
    #[value(name = "50hz")]
    Hz50,
    #[value(name = "60hz")]
    Hz60,
    Auto,
}

impl PlfArg {
    fn to_wire(self) -> i64 {
        match self {
            PlfArg::Hz50 => 0,
            PlfArg::Hz60 => 1,
            PlfArg::Auto => 2,
        }
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    let cli = Cli::parse();

    // TUI owns the terminal; MCP owns stdout (so logs go to stderr).
    if matches!(cli.cmd, Command::Mcp { .. }) {
        tracing_subscriber::fmt()
            .with_env_filter(tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()))
            .with_target(false)
            .with_writer(std::io::stderr)
            .init();
    } else if !matches!(cli.cmd, Command::Tui { .. }) {
        tracing_subscriber::fmt()
            .with_env_filter(tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()))
            .with_target(false)
            .init();
    }

    match cli.cmd {
        Command::Bridge {
            cameras,
            listen,
            udp,
            per_camera_ports,
            presets,
            max_speed,
            visca_pan_max,
            visca_tilt_max,
        } => {
            let pool = CameraPool::connect_all(&cameras).await?;
            for c in pool.list() {
                let st = c.client.state().await;
                info!(
                    "Camera {} '{}' (VISCA 0x{:02X}) -> {} ({}; pan {}..{}, tilt {}..{}, zoom {}..{})",
                    c.id,
                    c.name,
                    0x80 + c.id,
                    st.target,
                    st.model.as_deref().or(st.caps.software_id.as_deref()).unwrap_or("Precision 60"),
                    st.caps.pan.min,
                    st.caps.pan.max,
                    st.caps.tilt.min,
                    st.caps.tilt.max,
                    st.caps.zoom.min,
                    st.caps.zoom.max,
                );
            }
            let ranges = ViscaRanges {
                pan_max: visca_pan_max,
                tilt_max: visca_tilt_max,
                max_speed: max_speed.clamp(1, 15),
                ..Default::default()
            };
            let preset_store = Arc::new(Mutex::new(PresetStore::load(presets)));
            let bridge = ViscaBridge::new(pool.clone(), ranges, preset_store);

            let mut tasks = Vec::new();
            tasks.push(tokio::spawn(visca::serve_tcp(listen, bridge.clone())));
            if let Some(u) = udp {
                tasks.push(tokio::spawn(visca::serve_udp(u, bridge.clone())));
            }
            if per_camera_ports && pool.list().len() > 1 {
                for (i, c) in pool.list().iter().enumerate() {
                    let offset = (i + 1) as u16;
                    let pinned = bridge.pinned_to(c.id);
                    let tcp_addr = SocketAddr::new(listen.ip(), listen.port().saturating_add(offset));
                    info!("Dedicated TCP port for '{}' (0x81 -> cam {}): {tcp_addr}", c.name, c.id);
                    tasks.push(tokio::spawn(visca::serve_tcp(tcp_addr, pinned.clone())));
                    if let Some(u) = udp {
                        let udp_addr = SocketAddr::new(u.ip(), u.port().saturating_add(offset));
                        info!("Dedicated UDP port for '{}' (0x81 -> cam {}): {udp_addr}", c.name, c.id);
                        tasks.push(tokio::spawn(visca::serve_udp(udp_addr, pinned)));
                    }
                }
            }

            tokio::signal::ctrl_c().await?;
            info!("Shutting down cleanly...");
            for t in tasks {
                t.abort();
            }
            pool.stop_all().await;
            pool.close_all().await;
        }

        Command::Tui { cameras, presets } => {
            let pool = CameraPool::connect_all(&cameras).await?;
            let res = tui::run(pool.clone(), presets).await;
            pool.close_all().await;
            res?;
        }

        Command::Mcp { cameras, presets } => {
            let pool = CameraPool::connect_all(&cameras).await?;
            let preset_store = Arc::new(Mutex::new(PresetStore::load(presets)));
            let res = mcp::serve_stdio(pool.clone(), preset_store).await;
            pool.stop_all().await;
            pool.close_all().await;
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

        Command::Config {
            camera,
            flip,
            mirror,
            backlight,
            brightness_auto,
            brightness,
            wb_auto,
            wb,
            exposure,
            gamma_auto,
            gamma,
            ir,
            plf,
            video_format,
        } => {
            let cam = DoricClient::connect(&camera).await?;
            let cfg = cam
                .update_config(|c| {
                    if let Some(v) = flip { c.flip_mode = v.to_wire(); }
                    if let Some(v) = mirror { c.mirror_mode = v.to_wire(); }
                    if let Some(v) = backlight { c.backlight_on = v; }
                    if let Some(v) = brightness_auto { c.brightness_auto = v; }
                    if let Some(v) = brightness { c.brightness_level = v; }
                    if let Some(v) = wb_auto { c.whitebalance_auto = v; }
                    if let Some(v) = wb { c.whitebalance_level = v; }
                    if let Some(v) = exposure { c.exposure_compensation_level = v; }
                    if let Some(v) = gamma_auto { c.gamma_auto = v; }
                    if let Some(v) = gamma { c.gamma_level = v; }
                    if let Some(v) = ir { c.ir_mode_on = v; }
                    if let Some(v) = plf { c.power_line_frequency = v.to_wire(); }
                    if let Some(v) = video_format { c.video_format = v; }
                })
                .await?;
            println!("{}", serde_json::to_string_pretty(&cfg)?);
            cam.close().await;
        }

        Command::Osd { camera, action } => {
            let cam = DoricClient::connect(&camera).await?;
            match action {
                OsdCmd::Text { text, x, y, width, height } => cam.osd_show_text(&text, x, y, width, height).await?,
                OsdCmd::Square { x, y, width, height, filled } => cam.osd_draw_square(x, y, width, height, filled).await?,
                OsdCmd::Clear => cam.osd_clear().await?,
            }
            cam.close().await;
        }

        Command::Crop { camera, action } => {
            let cam = DoricClient::connect(&camera).await?;
            match action {
                CropCmd::Enable => cam.set_hunter_mode(true).await?,
                CropCmd::Disable => cam.set_hunter_mode(false).await?,
                CropCmd::Set { x, y, width, height } => cam.hunter_crop(x, y, width, height).await?,
                CropCmd::OpticalDigital { pan, tilt, optical_zoom, digital_zoom } => {
                    cam.set_pt_optical_digital(pan, tilt, optical_zoom, digital_zoom).await?;
                }
                CropCmd::SpeakertrackEnable => cam.set_speakertrack(true).await?,
                CropCmd::SpeakertrackDisable => cam.set_speakertrack(false).await?,
            }
            cam.close().await;
        }

        Command::Faces { camera, wait } => {
            let cam = DoricClient::connect(&camera).await?;
            cam.start_face_detection().await?;
            tokio::time::sleep(Duration::from_secs_f64(wait.max(0.1))).await;
            println!("{}", serde_json::to_string_pretty(&cam.state().await.faces)?);
            cam.close().await;
        }

        Command::Motion { camera, wait } => {
            let cam = DoricClient::connect(&camera).await?;
            tokio::time::sleep(Duration::from_secs_f64(wait.max(0.1))).await;
            let st = cam.state().await;
            if let Some(m) = st.motion {
                println!("Motion grid {}x{} ({} active, centroid={:?}):", m.cols, m.rows, m.active_cells, m.centroid());
                for row in m.cells.chunks(m.cols.max(1)) {
                    let line: String = row.iter().map(|&b| if b { '#' } else { '.' }).collect();
                    println!("  |{line}|");
                }
            } else {
                println!("No motion report received.");
            }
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
