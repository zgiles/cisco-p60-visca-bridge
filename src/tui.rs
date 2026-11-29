//! Interactive multi-camera terminal TUI for Cisco Precision 60 cameras.
//!
//! Supports two movement modes (toggle with `Tab`):
//! * **STEP** (default): exact `set_ptzf` micro-stepping down to ~4-5 motor units
//!   (speed 1..15, automatically scaled finer as you zoom in; `Shift+Arrow` or
//!   `Shift+WASD` always performs a single ultra-fine micro-step).
//! * **RAMP**: native continuous hardware motor ramps (`ramp_*`) for smooth long
//!   sweeps across the room.
//!
//! Also includes multi-camera switching (`n`/`N` or `F1`-`F7`), ISP toggles
//! (flip/mirror, backlight, IR), face detection, and an optional live 28x15
//! motion radar panel (`g`).

use std::io::{Stdout, Write, stdout};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use anyhow::Result;
use crossterm::cursor::{Hide, MoveTo, Show};
use crossterm::event::{self, Event, KeyCode, KeyEvent, KeyModifiers};
use crossterm::queue;
use crossterm::style::{Attribute, Color, ResetColor, SetAttribute, SetForegroundColor};
use crossterm::terminal::{
    Clear, ClearType, EnterAlternateScreen, LeaveAlternateScreen, disable_raw_mode, enable_raw_mode,
};

use crate::doric::{CallLed, CameraCaps, CameraPool, DoricClient, NativePosition};
use crate::visca::PresetStore;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DriveMode {
    Step,
    Ramp,
}

impl DriveMode {
    fn label(self) -> &'static str {
        match self {
            DriveMode::Step => "STEP (fine)",
            DriveMode::Ramp => "RAMP (continuous)",
        }
    }
}

struct TerminalGuard;

impl TerminalGuard {
    fn enter() -> Result<Self> {
        enable_raw_mode()?;
        let mut out = stdout();
        crossterm::execute!(out, EnterAlternateScreen, Hide)?;
        Ok(Self)
    }
}

impl Drop for TerminalGuard {
    fn drop(&mut self) {
        let mut out = stdout();
        let _ = crossterm::execute!(out, Show, LeaveAlternateScreen, ResetColor);
        let _ = disable_raw_mode();
    }
}

/// Compute `(pan, tilt, zoom, focus)` step sizes in native motor units for a given
/// speed (`1..=15`) and current zoom fraction (`0.0..=1.0`).
pub fn step_sizes(speed: i64, zoom_unit: f64) -> (i64, i64, i64, i64) {
    const PAN_TABLE: [i64; 15] = [5, 12, 25, 45, 70, 100, 135, 175, 220, 270, 320, 375, 430, 490, 560];
    const TILT_TABLE: [i64; 15] = [4, 8, 15, 25, 38, 52, 68, 85, 105, 125, 145, 165, 185, 205, 230];
    const ZOOM_TABLE: [i64; 15] = [40, 100, 200, 320, 460, 620, 800, 1000, 1200, 1400, 1600, 1800, 2000, 2200, 2500];
    const FOCUS_TABLE: [i64; 15] = [4, 8, 14, 20, 28, 36, 45, 55, 65, 75, 85, 95, 105, 115, 130];

    let idx = (speed.clamp(1, 15) - 1) as usize;
    let zoom_scale = 1.0 / (1.0 + 4.0 * zoom_unit.clamp(0.0, 1.0));
    let pan = ((PAN_TABLE[idx] as f64 * zoom_scale).round() as i64).max(4);
    let tilt = ((TILT_TABLE[idx] as f64 * zoom_scale).round() as i64).max(3);
    (pan, tilt, ZOOM_TABLE[idx], FOCUS_TABLE[idx])
}

/// Run the interactive PTZ TUI against one or more connected cameras.
pub async fn run(pool: CameraPool, presets_file: Option<PathBuf>) -> Result<()> {
    let _guard = TerminalGuard::enter()?;
    let mut out = stdout();
    let mut presets = PresetStore::load(presets_file);

    let mut active_idx: usize = 0;
    let mut mode = DriveMode::Step;
    let mut speed: i64 = 3;
    let mut led_idx: usize = 0;
    let leds = [CallLed::Off, CallLed::On, CallLed::Blink];
    let mut flip_cycle: usize = 0;
    let mut show_radar = false;
    let mut save_armed = false;
    let mut last_action = String::from("Connected — arrows/WASD move, Shift+arrows micro-step, Tab STEP/RAMP");

    let mut target = pool.list()[0].client.state().await.position.unwrap_or_default();
    let mut last_step_at = Instant::now() - Duration::from_secs(5);

    let mut pt_active: Option<(i8, i8, Instant)> = None;
    let mut zoom_active: Option<(i8, Instant)> = None;
    let mut focus_active: Option<(i8, Instant)> = None;
    let mut last_poll = Instant::now() - Duration::from_secs(1);

    let ramp_idle_stop = Duration::from_millis(180);
    let step_resync_idle = Duration::from_millis(700);

    loop {
        let cam_entry = &pool.list()[active_idx];
        let camera = &cam_entry.client;
        let cam_name = &cam_entry.name;

        let ramping = pt_active.is_some() || zoom_active.is_some() || focus_active.is_some();
        let poll_interval = if ramping || last_step_at.elapsed() < step_resync_idle {
            Duration::from_millis(120)
        } else {
            Duration::from_millis(450)
        };
        if last_poll.elapsed() >= poll_interval {
            if let Ok(pos) = camera.refresh_position().await
                && last_step_at.elapsed() >= step_resync_idle
            {
                target = pos;
            }
            last_poll = Instant::now();
        }

        if let Some((_, _, t)) = pt_active
            && t.elapsed() >= ramp_idle_stop
        {
            let _ = camera.drive_pt(0, 0, 1, 1).await;
            pt_active = None;
        }
        if let Some((_, t)) = zoom_active
            && t.elapsed() >= ramp_idle_stop
        {
            let _ = camera.drive_zoom(0, 1).await;
            zoom_active = None;
        }
        if let Some((_, t)) = focus_active
            && t.elapsed() >= ramp_idle_stop
        {
            let _ = camera.drive_focus(0, 1).await;
            focus_active = None;
        }

        let st = camera.state().await;
        let zoom_u = st.norm_position().map(|v| v.2).unwrap_or(0.0);
        render(
            &mut out,
            &pool,
            active_idx,
            &st,
            mode,
            speed,
            step_sizes(speed, zoom_u),
            leds[led_idx],
            show_radar,
            save_armed,
            &presets.list(cam_name),
            &last_action,
        )?;

        if event::poll(Duration::from_millis(35))?
            && let Event::Key(k) = event::read()?
        {
            if is_quit(&k) {
                break;
            }
            if save_armed {
                save_armed = false;
                if let KeyCode::Char(c) = k.code
                    && let Some(d) = c.to_digit(10)
                    && (1..=9).contains(&d)
                {
                    if let Ok(pos) = camera.refresh_position().await {
                        presets.save_preset(cam_name, d as u8, pos);
                        last_action = format!("[{cam_name}] Saved preset {d} (pan={}, tilt={}, zoom={})", pos.pan, pos.tilt, pos.zoom);
                    }
                    continue;
                }
                last_action = "Save preset cancelled".into();
                continue;
            }

            let shift = k.modifiers.contains(KeyModifiers::SHIFT);
            let caps = st.caps.clone();

            match k.code {
                // Multi-camera selection
                KeyCode::Char('n') if pool.list().len() > 1 => {
                    let _ = camera.stop_all().await;
                    pt_active = None;
                    zoom_active = None;
                    focus_active = None;
                    active_idx = (active_idx + 1) % pool.list().len();
                    let next = &pool.list()[active_idx];
                    target = next.client.refresh_position().await.unwrap_or_default();
                    last_action = format!("Switched to camera {}: {}", next.id, next.name);
                }
                KeyCode::Char('N') if pool.list().len() > 1 => {
                    let _ = camera.stop_all().await;
                    pt_active = None;
                    zoom_active = None;
                    focus_active = None;
                    active_idx = (active_idx + pool.list().len() - 1) % pool.list().len();
                    let next = &pool.list()[active_idx];
                    target = next.client.refresh_position().await.unwrap_or_default();
                    last_action = format!("Switched to camera {}: {}", next.id, next.name);
                }
                KeyCode::F(n) if (1..=7).contains(&n) && (n as usize) <= pool.list().len() => {
                    let _ = camera.stop_all().await;
                    pt_active = None;
                    zoom_active = None;
                    focus_active = None;
                    active_idx = (n - 1) as usize;
                    let next = &pool.list()[active_idx];
                    target = next.client.refresh_position().await.unwrap_or_default();
                    last_action = format!("Switched to camera {}: {}", next.id, next.name);
                }

                // Toggle STEP vs RAMP mode
                KeyCode::Tab => {
                    let _ = camera.stop_all().await;
                    pt_active = None;
                    zoom_active = None;
                    focus_active = None;
                    mode = match mode {
                        DriveMode::Step => DriveMode::Ramp,
                        DriveMode::Ramp => DriveMode::Step,
                    };
                    if let Ok(pos) = camera.refresh_position().await {
                        target = pos;
                    }
                    last_action = format!("Switched to {} mode", mode.label());
                }

                // Pan / Tilt
                KeyCode::Left | KeyCode::Char('a') | KeyCode::Char('A') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('A'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, -1, 0, &mut last_action).await;
                }
                KeyCode::Right | KeyCode::Char('d') | KeyCode::Char('D') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('D'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, 1, 0, &mut last_action).await;
                }
                KeyCode::Up | KeyCode::Char('w') | KeyCode::Char('W') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('W'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, 0, 1, &mut last_action).await;
                }
                KeyCode::Down | KeyCode::Char('s') | KeyCode::Char('S') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('S'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, 0, -1, &mut last_action).await;
                }
                KeyCode::Char('q') | KeyCode::Char('Q') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('Q'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, -1, 1, &mut last_action).await;
                }
                KeyCode::Char('e') | KeyCode::Char('E') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('E'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, 1, 1, &mut last_action).await;
                }
                KeyCode::Char('z') | KeyCode::Char('Z') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('Z'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, -1, -1, &mut last_action).await;
                }
                KeyCode::Char('c') | KeyCode::Char('C') => {
                    let fine = shift || matches!(k.code, KeyCode::Char('C'));
                    steer_pt(camera, mode, fine, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut pt_active, 1, -1, &mut last_action).await;
                }

                // Zoom
                KeyCode::Char('+') | KeyCode::Char('=') | KeyCode::PageUp => {
                    steer_zoom(camera, mode, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut zoom_active, 1, &mut last_action).await;
                }
                KeyCode::Char('-') | KeyCode::Char('_') | KeyCode::PageDown => {
                    steer_zoom(camera, mode, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut zoom_active, -1, &mut last_action).await;
                }

                // Focus
                KeyCode::Char(',') => {
                    steer_focus(camera, mode, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut focus_active, -1, &mut last_action).await;
                }
                KeyCode::Char('.') => {
                    steer_focus(camera, mode, speed, zoom_u, &caps, &mut target, &mut last_step_at, &mut focus_active, 1, &mut last_action).await;
                }
                KeyCode::Char('f') => {
                    let _ = camera.focus_auto().await;
                    last_action = "Triggered autofocus".into();
                }

                // Speed
                KeyCode::Char('[') => {
                    speed = (speed - 1).max(1);
                    let (ps, ts, zs, _) = step_sizes(speed, zoom_u);
                    last_action = format!("Speed = {speed}/15 (step pan ±{ps}, tilt ±{ts}, zoom ±{zs})");
                }
                KeyCode::Char(']') => {
                    speed = (speed + 1).min(15);
                    let (ps, ts, zs, _) = step_sizes(speed, zoom_u);
                    last_action = format!("Speed = {speed}/15 (step pan ±{ps}, tilt ±{ts}, zoom ±{zs})");
                }

                // Stop / Home
                KeyCode::Char(' ') => {
                    let _ = camera.stop_all().await;
                    pt_active = None;
                    zoom_active = None;
                    focus_active = None;
                    if let Ok(pos) = camera.refresh_position().await {
                        target = pos;
                    }
                    last_action = "STOP".into();
                }
                KeyCode::Char('h') | KeyCode::Char('0') | KeyCode::Home => {
                    pt_active = None;
                    zoom_active = None;
                    let _ = camera.home(true).await;
                    target.pan = 0;
                    target.tilt = 0;
                    target.zoom = caps.zoom.min;
                    last_step_at = Instant::now();
                    last_action = "Home (pan=0, tilt=0, wide)".into();
                }

                // Presets
                KeyCode::Char('m') => {
                    save_armed = true;
                    last_action = format!("[{cam_name}] Press 1-9 to SAVE preset (any other key cancels)");
                }
                KeyCode::Char(c @ '1'..='9') => {
                    let n = (c as u8) - b'0';
                    if let Some(pos) = presets.get(cam_name, n) {
                        let _ = camera.set_ptzf(Some(pos.pan), Some(pos.tilt), Some(pos.zoom), None).await;
                        target = pos;
                        last_step_at = Instant::now();
                        last_action = format!("[{cam_name}] Recalled preset {n}");
                    } else {
                        last_action = format!("[{cam_name}] Preset {n} is empty (press m then {n} to save)");
                    }
                }
                KeyCode::Char(c) if "!@#$%^&*(".contains(c) => {
                    let n = ("!@#$%^&*(".find(c).unwrap() + 1) as u8;
                    if let Ok(pos) = camera.refresh_position().await {
                        presets.save_preset(cam_name, n, pos);
                        last_action = format!("[{cam_name}] Saved preset {n}");
                    }
                }

                // ISP / Output / Telemetry controls
                KeyCode::Char('v') => {
                    flip_cycle = (flip_cycle + 1) % 4;
                    let (flip, mirror, label) = match flip_cycle {
                        0 => (1, 1, "normal"),
                        1 => (0, 1, "flip ON"),
                        2 => (1, 0, "mirror ON"),
                        _ => (0, 0, "flip + mirror ON"),
                    };
                    let _ = camera
                        .update_config(|c| {
                            c.flip_mode = flip;
                            c.mirror_mode = mirror;
                        })
                        .await;
                    last_action = format!("Orientation -> {label}");
                }
                KeyCode::Char('b') => {
                    let next_bl = !st.config.backlight_on;
                    let _ = camera.update_config(|c| c.backlight_on = next_bl).await;
                    last_action = format!("Backlight -> {}", if next_bl { "ON" } else { "OFF" });
                }
                KeyCode::Char('i') => {
                    let next_ir = !st.config.ir_mode_on;
                    let _ = camera.update_config(|c| c.ir_mode_on = next_ir).await;
                    last_action = format!("IR mode -> {}", if next_ir { "ON" } else { "OFF" });
                }
                KeyCode::Char('t') => {
                    let _ = camera.start_face_detection().await;
                    last_action = "Enabled on-camera face detection".into();
                }
                KeyCode::Char('g') => {
                    show_radar = !show_radar;
                    last_action = format!("Motion radar -> {}", if show_radar { "ON" } else { "OFF" });
                }
                KeyCode::Char('o') => {
                    let _ = camera.osd_clear().await;
                    last_action = "Cleared camera OSD".into();
                }
                KeyCode::Char('l') => {
                    led_idx = (led_idx + 1) % leds.len();
                    let _ = camera.set_call_led(leds[led_idx]).await;
                    last_action = format!("Call LED -> {:?}", leds[led_idx]);
                }
                KeyCode::Char('p') => {
                    let powered = st.status.map(|s| s.powered).unwrap_or(true);
                    let _ = camera.power(!powered).await;
                    let _ = camera.refresh_status().await;
                    last_action = format!("Power -> {}", if !powered { "ON" } else { "STANDBY" });
                }

                _ => {}
            }
        }
    }

    pool.stop_all().await;
    Ok(())
}

fn is_quit(k: &KeyEvent) -> bool {
    matches!(k.code, KeyCode::Esc | KeyCode::Char('x'))
        || (k.code == KeyCode::Char('c') && k.modifiers.contains(KeyModifiers::CONTROL))
}

#[allow(clippy::too_many_arguments)]
async fn steer_pt(
    cam: &DoricClient,
    mode: DriveMode,
    micro: bool,
    speed: i64,
    zoom_u: f64,
    caps: &CameraCaps,
    target: &mut NativePosition,
    last_step_at: &mut Instant,
    active: &mut Option<(i8, i8, Instant)>,
    pd: i8,
    td: i8,
    last_action: &mut String,
) {
    if mode == DriveMode::Step || micro {
        let eff_speed = if micro { 1 } else { speed };
        let (ps, ts, _, _) = step_sizes(eff_speed, zoom_u);
        let new_pan = caps.pan.clamp(target.pan - i64::from(pd) * ps);
        let new_tilt = caps.tilt.clamp(target.tilt + i64::from(td) * ts);
        target.pan = new_pan;
        target.tilt = new_tilt;
        *last_step_at = Instant::now();
        let _ = cam.set_ptzf(Some(new_pan), Some(new_tilt), None, None).await;
        *last_action = format!(
            "{} -> pan {:+}, tilt {:+} (step ±{}/±{})",
            if micro { "Micro-step" } else { "Step" },
            new_pan,
            new_tilt,
            ps,
            ts
        );
    } else {
        let tilt_speed = ((speed + 1) / 2).max(1);
        let need_send = match *active {
            Some((p, t, _)) => p != pd || t != td,
            None => true,
        };
        if need_send {
            let _ = cam.drive_pt(pd, td, speed, tilt_speed).await;
        }
        *active = Some((pd, td, Instant::now()));
        *last_action = format!("Ramp pan={pd:+} tilt={td:+} (speed {speed}/{tilt_speed})");
    }
}

#[allow(clippy::too_many_arguments)]
async fn steer_zoom(
    cam: &DoricClient,
    mode: DriveMode,
    speed: i64,
    zoom_u: f64,
    caps: &CameraCaps,
    target: &mut NativePosition,
    last_step_at: &mut Instant,
    active: &mut Option<(i8, Instant)>,
    dir: i8,
    last_action: &mut String,
) {
    if mode == DriveMode::Step {
        let (_, _, zs, _) = step_sizes(speed, zoom_u);
        let new_z = caps.zoom.clamp(target.zoom + i64::from(dir) * zs);
        target.zoom = new_z;
        *last_step_at = Instant::now();
        let _ = cam.set_ptzf(None, None, Some(new_z), None).await;
        *last_action = format!("Zoom {} -> {} (step ±{})", if dir > 0 { "IN" } else { "OUT" }, new_z, zs);
    } else {
        let need_send = match *active {
            Some((d, _)) => d != dir,
            None => true,
        };
        if need_send {
            let _ = cam.drive_zoom(dir, speed).await;
        }
        *active = Some((dir, Instant::now()));
        *last_action = format!("Ramp zoom {} (speed {speed})", if dir > 0 { "IN" } else { "OUT" });
    }
}

#[allow(clippy::too_many_arguments)]
async fn steer_focus(
    cam: &DoricClient,
    mode: DriveMode,
    speed: i64,
    zoom_u: f64,
    caps: &CameraCaps,
    target: &mut NativePosition,
    last_step_at: &mut Instant,
    active: &mut Option<(i8, Instant)>,
    dir: i8,
    last_action: &mut String,
) {
    if mode == DriveMode::Step {
        let (_, _, _, fs) = step_sizes(speed, zoom_u);
        let new_f = caps.focus.clamp(target.focus + i64::from(dir) * fs);
        target.focus = new_f;
        *last_step_at = Instant::now();
        let _ = cam.set_ptzf(None, None, None, Some(new_f)).await;
        *last_action = format!("Focus {} -> {} (step ±{})", if dir > 0 { "FAR" } else { "NEAR" }, new_f, fs);
    } else {
        let need_send = match *active {
            Some((d, _)) => d != dir,
            None => true,
        };
        if need_send {
            let _ = cam.drive_focus(dir, speed).await;
        }
        *active = Some((dir, Instant::now()));
        *last_action = format!("Ramp focus {} (speed {speed})", if dir > 0 { "FAR" } else { "NEAR" });
    }
}

fn bar_bipolar(norm: f64, width: usize) -> String {
    let mid = width / 2;
    let pos = (((norm.clamp(-1.0, 1.0) + 1.0) / 2.0) * (width - 1) as f64).round() as usize;
    let mut s = String::with_capacity(width + 2);
    s.push('[');
    for i in 0..width {
        if i == pos {
            s.push('#');
        } else if i == mid {
            s.push('|');
        } else {
            s.push('-');
        }
    }
    s.push(']');
    s
}

fn bar_unit(unit: f64, width: usize) -> String {
    let fill = (unit.clamp(0.0, 1.0) * width as f64).round() as usize;
    let mut s = String::with_capacity(width + 2);
    s.push('[');
    for i in 0..width {
        s.push(if i < fill { '#' } else { '-' });
    }
    s.push(']');
    s
}

#[allow(clippy::too_many_arguments)]
fn render(
    out: &mut Stdout,
    pool: &CameraPool,
    active_idx: usize,
    st: &crate::doric::CameraState,
    mode: DriveMode,
    speed: i64,
    steps: (i64, i64, i64, i64),
    led: CallLed,
    show_radar: bool,
    save_armed: bool,
    presets: &[u8],
    last_action: &str,
) -> Result<()> {
    let (pan_n, tilt_n, zoom_u, focus_u) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
    let pos = st.position.unwrap_or_default();
    let powered = st.status.map(|s| s.powered).unwrap_or(true);
    let model = st.model.as_deref().or(st.caps.software_id.as_deref()).unwrap_or("Precision 60");

    queue!(out, MoveTo(0, 0), Clear(ClearType::All))?;
    queue!(out, SetAttribute(Attribute::Bold), SetForegroundColor(Color::Cyan))?;
    writeln!(out, "  Cisco Precision 60 PTZ Controller (DORIC)\r")?;
    queue!(out, ResetColor)?;

    if pool.list().len() > 1 {
        write!(out, "  Cameras: ")?;
        for (i, c) in pool.list().iter().enumerate() {
            if i == active_idx {
                queue!(out, SetAttribute(Attribute::Bold), SetForegroundColor(Color::Green))?;
                write!(out, "[{}:{}] ", c.id, c.name)?;
                queue!(out, ResetColor)?;
            } else {
                write!(out, "{}:{} ", c.id, c.name)?;
            }
        }
        writeln!(out, "(n/N or F1-F7)\r")?;
    }

    writeln!(
        out,
        "  Target: {}  |  Model: {}  |  Link: {}  |  Power: {}\r",
        st.target,
        model,
        if st.connected { "OK" } else { "LOST" },
        if powered { "ON" } else { "STANDBY" },
    )?;
    writeln!(out, "  -----------------------------------------------------------------------\r")?;
    writeln!(out, "  Pan   {}  {:+.2}  (raw {:+5} / {}..{})\r", bar_bipolar(pan_n, 31), pan_n, pos.pan, st.caps.pan.min, st.caps.pan.max)?;
    writeln!(out, "  Tilt  {}  {:+.2}  (raw {:+5} / {}..{})\r", bar_bipolar(tilt_n, 31), tilt_n, pos.tilt, st.caps.tilt.min, st.caps.tilt.max)?;
    writeln!(out, "  Zoom  {}  {:4.0}% (raw {:5} / {}..{})\r", bar_unit(zoom_u, 31), zoom_u * 100.0, pos.zoom, st.caps.zoom.min, st.caps.zoom.max)?;
    writeln!(out, "  Focus {}  {:4.0}% (raw {:5} / {}..{})\r", bar_unit(focus_u, 31), focus_u * 100.0, pos.focus, st.caps.focus.min, st.caps.focus.max)?;
    writeln!(out, "  -----------------------------------------------------------------------\r")?;
    let step_info = if mode == DriveMode::Step {
        format!("  (step pan ±{}, tilt ±{}, zoom ±{})", steps.0, steps.1, steps.2)
    } else {
        String::new()
    };
    writeln!(out, "  Mode: {}  |  Speed: {:2}/15{}\r", mode.label(), speed, step_info)?;
    let motion_cells = st.motion.as_ref().map(|m| m.active_cells).unwrap_or(0);
    writeln!(
        out,
        "  LED: {:?} | BL: {} | IR: {} | Faces: {} | Motion: {} cells | Presets: {:?}\r",
        led,
        if st.config.backlight_on { "ON" } else { "off" },
        if st.config.ir_mode_on { "ON" } else { "off" },
        st.faces.len(),
        motion_cells,
        presets
    )?;
    writeln!(out, "\r")?;
    queue!(out, SetForegroundColor(Color::Yellow))?;
    writeln!(out, "  Controls:\r")?;
    queue!(out, ResetColor)?;
    writeln!(out, "    Arrows / WASD   Pan & Tilt          Shift+Arrows/WASD  Ultra-fine micro-step\r")?;
    writeln!(out, "    Q E Z C         Diagonal move       Tab                Toggle STEP / RAMP mode\r")?;
    writeln!(out, "    + / - (PgUp/Dn) Zoom In / Out       Space              Immediate STOP\r")?;
    writeln!(out, "    [ / ]           Speed 1..15         h / 0              Home (center + wide)\r")?;
    writeln!(out, "    f               Autofocus           , / .              Focus Near / Far\r")?;
    writeln!(out, "    1..9            Recall preset       m then 1..9        Save preset (or Shift+1..9)\r")?;
    writeln!(out, "    v / b / i       Flip+Mirror/BL/IR   t / g              Face detect / Motion radar\r")?;
    writeln!(out, "    o / l / p       OSD clear/LED/Power x / Esc / ^C       Quit cleanly\r")?;
    if show_radar {
        writeln!(out, "\r")?;
        if let Some(m) = &st.motion {
            writeln!(out, "  Motion Radar ({}x{}, {} active, {} faces):\r", m.cols, m.rows, m.active_cells, st.faces.len())?;
            for row in m.cells.chunks(m.cols.max(1)) {
                let line: String = row.iter().map(|&b| if b { '#' } else { '.' }).collect();
                writeln!(out, "    |{line}|\r")?;
            }
        } else {
            writeln!(out, "  Motion Radar: waiting for motion report...\r")?;
        }
    }
    writeln!(out, "\r")?;
    if save_armed {
        queue!(out, SetForegroundColor(Color::Green), SetAttribute(Attribute::Bold))?;
    } else {
        queue!(out, SetForegroundColor(Color::DarkGrey))?;
    }
    writeln!(out, "  Status: {last_action}\r")?;
    queue!(out, ResetColor)?;
    out.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_sizes_scale_with_speed_and_zoom() {
        let (p1, t1, z1, _) = step_sizes(1, 0.0);
        let (p3, t3, z3, _) = step_sizes(3, 0.0);
        let (p15, t15, z15, _) = step_sizes(15, 0.0);
        assert!(p1 < p3 && p3 < p15);
        assert!(t1 < t3 && t3 < t15);
        assert!(z1 < z3 && z3 < z15);
        assert_eq!((p1, t1), (5, 4));
        let (p3_tele, t3_tele, _, _) = step_sizes(3, 1.0);
        assert!(p3_tele < p3 && p3_tele >= 4);
        assert!(t3_tele < t3 && t3_tele >= 3);
    }
}
