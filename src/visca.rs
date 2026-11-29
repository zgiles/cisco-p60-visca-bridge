//! Multi-camera VISCA-TCP and VISCA-over-IP (UDP) bridge server backed by `CameraPool`.
//!
//! * **Native VISCA addressing (`0x81..0x87`, broadcast `0x88`)**: routes commands
//!   to cameras 1..7 on a single port, replying with the corresponding source byte
//!   (`0x90` for camera 1, `0xA0` for camera 2, …, `0xF0` for camera 7).
//! * **Per-camera port mode**: optional dedicated port per camera where `0x81`
//!   addresses that specific camera (for controllers hardcoded to address 1).
//! * **Protocol auto-detection on TCP**: accepts both raw `8x ... FF` VISCA and
//!   Sony 8-byte VISCA-over-IP framing on the same TCP listener.
//! * **Full PTZ + Sony VISCA imaging controls**: pan/tilt/zoom/focus, presets,
//!   power, plus picture flip, mirror (LR reverse), backlight, white balance,
//!   auto-exposure / brightness, exposure compensation, IR mode, OSD off, and tally LED.

use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::{Context, Result};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream, UdpSocket};
use tokio::sync::Mutex;
use tracing::{debug, info, warn};

use crate::doric::{CallLed, CameraPool, DoricClient, NativePosition};

pub const VOIP_COMMAND: u16 = 0x0100;
pub const VOIP_INQUIRY: u16 = 0x0110;
pub const VOIP_REPLY: u16 = 0x0111;
pub const VOIP_CONTROL: u16 = 0x0200;
pub const VOIP_CONTROL_REPLY: u16 = 0x0201;

/// Classic Sony/PTZOptics signed 16-bit VISCA coordinate limits.
#[derive(Debug, Clone, Copy)]
pub struct ViscaRanges {
    pub pan_max: i16,
    pub tilt_max: i16,
    pub zoom_max: u16,
    pub focus_min: u16,
    pub focus_max: u16,
    pub max_speed: i64,
}

impl Default for ViscaRanges {
    fn default() -> Self {
        Self {
            pan_max: 2448,
            tilt_max: 1200,
            zoom_max: 0x4000,
            focus_min: 0x1000,
            focus_max: 0xC000,
            max_speed: 15,
        }
    }
}

pub fn nibbles(v: u16) -> [u8; 4] {
    [
        ((v >> 12) & 0xF) as u8,
        ((v >> 8) & 0xF) as u8,
        ((v >> 4) & 0xF) as u8,
        (v & 0xF) as u8,
    ]
}

pub fn from_nibbles(b: &[u8]) -> Option<u16> {
    if b.len() < 4 || b.iter().take(4).any(|&x| x > 0xF) {
        return None;
    }
    Some(((b[0] as u16) << 12) | ((b[1] as u16) << 8) | ((b[2] as u16) << 4) | (b[3] as u16))
}

pub fn voip_wrap(kind: u16, seq: u32, payload: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(8 + payload.len());
    v.extend_from_slice(&kind.to_be_bytes());
    v.extend_from_slice(&(payload.len() as u16).to_be_bytes());
    v.extend_from_slice(&seq.to_be_bytes());
    v.extend_from_slice(payload);
    v
}

pub fn voip_parse(d: &[u8]) -> Option<(u16, u32, &[u8])> {
    if d.len() < 8 {
        return None;
    }
    let kind = u16::from_be_bytes([d[0], d[1]]);
    let len = u16::from_be_bytes([d[2], d[3]]) as usize;
    let seq = u32::from_be_bytes([d[4], d[5], d[6], d[7]]);
    let p = d.get(8..8 + len)?;
    Some((kind, seq, p))
}

/// Multi-camera preset store (`camera_name -> preset_number -> NativePosition`).
/// Also reads legacy flat `{ "1": { ... } }` files under `"cam1"`.
pub struct PresetStore {
    path: Option<PathBuf>,
    cameras: BTreeMap<String, BTreeMap<u8, NativePosition>>,
}

impl PresetStore {
    pub fn load(path: Option<PathBuf>) -> Self {
        let mut cameras: BTreeMap<String, BTreeMap<u8, NativePosition>> = BTreeMap::new();
        if let Some(bytes) = path.as_ref().and_then(|p| std::fs::read(p).ok()) {
            if let Ok(nested) = serde_json::from_slice::<BTreeMap<String, BTreeMap<u8, NativePosition>>>(&bytes) {
                cameras = nested;
            } else if let Ok(flat) = serde_json::from_slice::<BTreeMap<u8, NativePosition>>(&bytes) {
                cameras.insert("cam1".to_string(), flat);
            }
        }
        Self { path, cameras }
    }

    pub fn save_preset(&mut self, cam_key: &str, n: u8, pos: NativePosition) {
        self.cameras.entry(cam_key.to_string()).or_default().insert(n, pos);
        self.flush();
    }

    pub fn remove_preset(&mut self, cam_key: &str, n: u8) {
        if let Some(m) = self.cameras.get_mut(cam_key) {
            m.remove(&n);
        }
        self.flush();
    }

    pub fn get(&self, cam_key: &str, n: u8) -> Option<NativePosition> {
        self.cameras.get(cam_key).and_then(|m| m.get(&n)).copied()
    }

    pub fn list(&self, cam_key: &str) -> Vec<u8> {
        self.cameras.get(cam_key).map(|m| m.keys().copied().collect()).unwrap_or_default()
    }

    fn flush(&self) {
        let Some(p) = &self.path else { return };
        if let Some(parent) = p.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Ok(json) = serde_json::to_vec_pretty(&self.cameras)
            && let Err(e) = std::fs::write(p, json)
        {
            warn!("failed to write presets to {}: {e}", p.display());
        }
    }
}

/// Shared VISCA-to-DORIC translator supporting 1..=7 cameras via native VISCA addressing.
#[derive(Clone)]
pub struct ViscaBridge {
    pool: CameraPool,
    /// When `Some(id)`, every non-broadcast VISCA address (`0x81..0x87`) routes to this camera ID.
    pinned_camera_id: Option<u8>,
    ranges: ViscaRanges,
    presets: Arc<Mutex<PresetStore>>,
    autofocus: Arc<Mutex<BTreeMap<u8, bool>>>,
}

impl ViscaBridge {
    pub fn new(pool: CameraPool, ranges: ViscaRanges, presets: Arc<Mutex<PresetStore>>) -> Self {
        Self { pool, pinned_camera_id: None, ranges, presets, autofocus: Arc::new(Mutex::new(BTreeMap::new())) }
    }

    /// Create a per-camera view where address `0x81` routes directly to `camera_id`.
    pub fn pinned_to(&self, camera_id: u8) -> Self {
        Self {
            pool: self.pool.clone(),
            pinned_camera_id: Some(camera_id),
            ranges: self.ranges,
            presets: self.presets.clone(),
            autofocus: self.autofocus.clone(),
        }
    }

    pub fn pool(&self) -> &CameraPool {
        &self.pool
    }

    fn reply_header(addr: u8) -> u8 {
        ((addr.clamp(1, 7) + 8) << 4) & 0xF0
    }

    fn ack_and_complete(addr: u8) -> Vec<Vec<u8>> {
        let h = Self::reply_header(addr);
        vec![vec![h, 0x41, 0xFF], vec![h, 0x51, 0xFF]]
    }

    fn err_syntax(addr: u8) -> Vec<Vec<u8>> {
        vec![vec![Self::reply_header(addr), 0x60, 0x02, 0xFF]]
    }

    fn err_not_executable(addr: u8) -> Vec<Vec<u8>> {
        vec![vec![Self::reply_header(addr), 0x61, 0x41, 0xFF]]
    }

    fn map_pt_speed(&self, visca_speed: u8, visca_max: u8) -> i64 {
        let frac = (visca_speed.max(1) as f64 / visca_max as f64).clamp(0.0, 1.0);
        (frac * self.ranges.max_speed as f64).round().clamp(1.0, self.ranges.max_speed as f64) as i64
    }

    fn map_zoom_speed(&self, visca_speed: u8) -> i64 {
        let frac = ((visca_speed.min(7) + 1) as f64 / 8.0).clamp(0.0, 1.0);
        (frac * self.ranges.max_speed as f64).round().clamp(1.0, self.ranges.max_speed as f64) as i64
    }

    /// Translate one raw VISCA message (`8x ... FF`) and return VISCA reply packets.
    /// Returns `(replies, started_continuous_drive)`.
    pub async fn handle_visca(&self, msg: &[u8]) -> (Vec<Vec<u8>>, bool) {
        if msg.len() < 3 || (msg[0] & 0x80) == 0 || *msg.last().unwrap() != 0xFF {
            return (Self::err_syntax(1), false);
        }

        let dest = msg[0] & 0x0F;

        // Broadcast address set: 88 30 01 FF -> report chain length + 1
        if msg == [0x88, 0x30, 0x01, 0xFF] {
            let count = if self.pinned_camera_id.is_some() { 1u8 } else { self.pool.list().len().min(7) as u8 };
            return (vec![vec![0x88, 0x30, count + 1, 0xFF]], false);
        }

        // Broadcast command (0x88): apply to all cameras in scope, no ACK per VISCA spec (except IF_Clear).
        if dest == 0x08 {
            if msg.len() == 5 && msg[1..4] == [0x01, 0x00, 0x01] {
                return (vec![vec![0x88, 0x01, 0x00, 0x01, 0xFF]], false);
            }
            if msg[1] == 0x01 {
                let mut any_drive = false;
                let targets: Vec<(u8, String, DoricClient)> = match self.pinned_camera_id {
                    Some(id) => self
                        .pool
                        .by_id(id)
                        .map(|c| vec![(c.id, c.name.clone(), c.client.clone())])
                        .unwrap_or_default(),
                    None => self.pool.list().iter().map(|c| (c.id, c.name.clone(), c.client.clone())).collect(),
                };
                for (id, name, client) in targets {
                    let (_, drv) = self.handle_command(id, &name, &client, &msg[2..msg.len() - 1]).await;
                    any_drive |= drv;
                }
                return (Vec::new(), any_drive);
            }
            return (Vec::new(), false);
        }

        let target_id = self.pinned_camera_id.unwrap_or(dest);
        let reply_addr = if self.pinned_camera_id.is_some() { dest.clamp(1, 7) } else { target_id.clamp(1, 7) };
        let Some(cam) = self.pool.by_id(target_id) else {
            return (Self::err_not_executable(reply_addr), false);
        };

        // IF_Clear: 8x 01 00 01 FF
        if msg.len() == 5 && msg[1..4] == [0x01, 0x00, 0x01] {
            return (vec![vec![Self::reply_header(reply_addr), 0x50, 0xFF]], false);
        }
        // Command cancel: 8x 2y FF
        if msg.len() == 3 && (msg[1] & 0xF0) == 0x20 {
            let _ = cam.client.stop_all().await;
            return (vec![vec![Self::reply_header(reply_addr), 0x60 | (msg[1] & 0x0F), 0x04, 0xFF]], false);
        }

        match msg[1] {
            0x01 => self.handle_command(reply_addr, &cam.name, &cam.client, &msg[2..msg.len() - 1]).await,
            0x09 => (self.handle_inquiry(reply_addr, &cam.client, &msg[2..msg.len() - 1]).await, false),
            _ => (Self::err_syntax(reply_addr), false),
        }
    }

    async fn handle_command(&self, addr: u8, cam_name: &str, camera: &DoricClient, body: &[u8]) -> (Vec<Vec<u8>>, bool) {
        match body {
            // Pan-Tilt Drive: 06 01 vv ww pp tt
            [0x06, 0x01, vv, ww, pp, tt] => {
                let pdir = match pp {
                    0x01 => -1i8,
                    0x02 => 1i8,
                    0x03 => 0i8,
                    _ => return (Self::err_syntax(addr), false),
                };
                let tdir = match tt {
                    0x01 => 1i8,
                    0x02 => -1i8,
                    0x03 => 0i8,
                    _ => return (Self::err_syntax(addr), false),
                };
                let ps = self.map_pt_speed(*vv, 0x18);
                let ts = self.map_pt_speed(*ww, 0x14);
                match camera.drive_pt(pdir, tdir, ps, ts).await {
                    Ok(()) => (Self::ack_and_complete(addr), pdir != 0 || tdir != 0),
                    Err(e) => {
                        warn!("DORIC drive_pt failed: {e}");
                        (Self::err_not_executable(addr), false)
                    }
                }
            }

            // Pan-Tilt Absolute: 06 02 vv ww p0 p1 p2 p3 t0 t1 t2 t3
            [0x06, 0x02, _vv, _ww, p0, p1, p2, p3, t0, t1, t2, t3] => {
                let (Some(p), Some(t)) = (from_nibbles(&[*p0, *p1, *p2, *p3]), from_nibbles(&[*t0, *t1, *t2, *t3])) else {
                    return (Self::err_syntax(addr), false);
                };
                let pan_norm = (p as i16 as f64 / self.ranges.pan_max as f64).clamp(-1.0, 1.0);
                let tilt_norm = (t as i16 as f64 / self.ranges.tilt_max as f64).clamp(-1.0, 1.0);
                match camera.goto_norm(Some(pan_norm), Some(tilt_norm), None).await {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Pan-Tilt Relative: 06 03 vv ww p0 p1 p2 p3 t0 t1 t2 t3
            [0x06, 0x03, _vv, _ww, p0, p1, p2, p3, t0, t1, t2, t3] => {
                let (Some(dp), Some(dt)) = (from_nibbles(&[*p0, *p1, *p2, *p3]), from_nibbles(&[*t0, *t1, *t2, *t3])) else {
                    return (Self::err_syntax(addr), false);
                };
                let st = camera.state().await;
                let (cur_p, cur_t, _, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let np = (cur_p + (dp as i16 as f64 / self.ranges.pan_max as f64)).clamp(-1.0, 1.0);
                let nt = (cur_t + (dt as i16 as f64 / self.ranges.tilt_max as f64)).clamp(-1.0, 1.0);
                match camera.goto_norm(Some(np), Some(nt), None).await {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Pan-Tilt Home / Reset: 06 04 | 06 05
            [0x06, 0x04] | [0x06, 0x05] => match camera.home(false).await {
                Ok(()) => (Self::ack_and_complete(addr), false),
                Err(_) => (Self::err_not_executable(addr), false),
            },

            // Zoom Drive: 04 07 xx
            [0x04, 0x07, code] => {
                let (dir, spd) = match *code {
                    0x00 => (0i8, 1),
                    0x02 => (1i8, self.map_zoom_speed(3)),
                    0x03 => (-1i8, self.map_zoom_speed(3)),
                    c if (0x20..=0x27).contains(&c) => (1i8, self.map_zoom_speed(c & 0x07)),
                    c if (0x30..=0x37).contains(&c) => (-1i8, self.map_zoom_speed(c & 0x07)),
                    _ => return (Self::err_syntax(addr), false),
                };
                match camera.drive_zoom(dir, spd).await {
                    Ok(()) => (Self::ack_and_complete(addr), dir != 0),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Zoom Direct: 04 47 z0 z1 z2 z3
            [0x04, 0x47, z0, z1, z2, z3] => {
                let Some(z) = from_nibbles(&[*z0, *z1, *z2, *z3]) else { return (Self::err_syntax(addr), false) };
                let u = (z as f64 / self.ranges.zoom_max as f64).clamp(0.0, 1.0);
                match camera.goto_norm(None, None, Some(u)).await {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Focus Drive: 04 08 xx
            [0x04, 0x08, code] => {
                let (dir, spd) = match *code {
                    0x00 => (0i8, 1),
                    0x02 => (1i8, self.map_zoom_speed(3)),
                    0x03 => (-1i8, self.map_zoom_speed(3)),
                    c if (0x20..=0x27).contains(&c) => (1i8, self.map_zoom_speed(c & 0x07)),
                    c if (0x30..=0x37).contains(&c) => (-1i8, self.map_zoom_speed(c & 0x07)),
                    _ => return (Self::err_syntax(addr), false),
                };
                match camera.drive_focus(dir, spd).await {
                    Ok(()) => (Self::ack_and_complete(addr), dir != 0),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Focus Auto / Manual / Toggle: 04 38 02|03|10
            [0x04, 0x38, mode] => {
                let mut af_map = self.autofocus.lock().await;
                let cur = *af_map.get(&addr).unwrap_or(&true);
                let on = match *mode {
                    0x02 => true,
                    0x03 => false,
                    0x10 => !cur,
                    _ => return (Self::err_syntax(addr), false),
                };
                af_map.insert(addr, on);
                drop(af_map);
                if on {
                    let _ = camera.focus_auto().await;
                }
                let _ = camera.update_config(|c| c.focus_mode = if on { 1 } else { 0 }).await;
                (Self::ack_and_complete(addr), false)
            }

            // Focus One-Push: 04 18 01
            [0x04, 0x18, 0x01] => match camera.focus_auto().await {
                Ok(()) => (Self::ack_and_complete(addr), false),
                Err(_) => (Self::err_not_executable(addr), false),
            },

            // Focus Direct: 04 48 f0 f1 f2 f3
            [0x04, 0x48, f0, f1, f2, f3] => {
                let Some(f) = from_nibbles(&[*f0, *f1, *f2, *f3]) else { return (Self::err_syntax(addr), false) };
                let u = ((f as f64 - self.ranges.focus_min as f64)
                    / (self.ranges.focus_max as f64 - self.ranges.focus_min as f64))
                    .clamp(0.0, 1.0);
                let caps = camera.state().await.caps;
                let native_f = caps.focus.dev_of_unit(u);
                self.autofocus.lock().await.insert(addr, false);
                match camera.set_ptzf(None, None, None, Some(native_f)).await {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // Memory Preset: 04 3F op n (0=reset, 1=set, 2=recall)
            [0x04, 0x3F, op, n] => match *op {
                0x00 => {
                    self.presets.lock().await.remove_preset(cam_name, *n);
                    (Self::ack_and_complete(addr), false)
                }
                0x01 => match camera.refresh_position().await {
                    Ok(pos) => {
                        self.presets.lock().await.save_preset(cam_name, *n, pos);
                        (Self::ack_and_complete(addr), false)
                    }
                    Err(_) => (Self::err_not_executable(addr), false),
                },
                0x02 => {
                    let pos = self.presets.lock().await.get(cam_name, *n);
                    let Some(pos) = pos else { return (Self::err_not_executable(addr), false) };
                    match camera.set_ptzf(Some(pos.pan), Some(pos.tilt), Some(pos.zoom), None).await {
                        Ok(()) => (Self::ack_and_complete(addr), false),
                        Err(_) => (Self::err_not_executable(addr), false),
                    }
                }
                _ => (Self::err_syntax(addr), false),
            },

            // Power: 04 00 02 (on) | 03 (standby)
            [0x04, 0x00, p] if *p == 0x02 || *p == 0x03 => match camera.power(*p == 0x02).await {
                Ok(()) => (Self::ack_and_complete(addr), false),
                Err(_) => (Self::err_not_executable(addr), false),
            },

            // --------------------------------- Sony VISCA imaging/output controls

            // CAM_PictureFlip: 04 66 02 (on) | 03 (off)
            [0x04, 0x66, p] if *p == 0x02 || *p == 0x03 => {
                let mode = if *p == 0x02 { 0 } else { 1 };
                match camera.update_config(|c| c.flip_mode = mode).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_LR_Reverse (Mirror): 04 61 02 (on) | 03 (off)
            [0x04, 0x61, p] if *p == 0x02 || *p == 0x03 => {
                let mode = if *p == 0x02 { 0 } else { 1 };
                match camera.update_config(|c| c.mirror_mode = mode).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_BackLight: 04 33 02 (on) | 03 (off)
            [0x04, 0x33, p] if *p == 0x02 || *p == 0x03 => {
                let on = *p == 0x02;
                match camera.update_config(|c| c.backlight_on = on).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_WB: 04 35 00 (auto) | 05 (manual)
            [0x04, 0x35, p] if *p == 0x00 || *p == 0x05 => {
                let auto = *p == 0x00;
                match camera.update_config(|c| c.whitebalance_auto = auto).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_AE: 04 39 00 (full auto) | 03 (manual) | 0D (bright)
            [0x04, 0x39, p] if matches!(*p, 0x00 | 0x03 | 0x0D) => {
                let auto = *p == 0x00;
                match camera.update_config(|c| c.brightness_auto = auto).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_Bright: 04 0D 00 (reset) | 02 (up) | 03 (down)
            [0x04, 0x0D, p] if matches!(*p, 0x00 | 0x02 | 0x03) => {
                let res = camera
                    .update_config(|c| {
                        c.brightness_auto = false;
                        match *p {
                            0x00 => c.brightness_level = 0,
                            0x02 => c.brightness_level = (c.brightness_level + 1).min(31),
                            0x03 => c.brightness_level = (c.brightness_level - 1).max(0),
                            _ => {}
                        }
                    })
                    .await;
                match res {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_Bright Direct: 04 4D 00 00 0p 0q
            [0x04, 0x4D, 0x00, 0x00, p, q] if *p <= 0x0F && *q <= 0x0F => {
                let level = i64::from((*p << 4) | *q);
                match camera
                    .update_config(|c| {
                        c.brightness_auto = false;
                        c.brightness_level = level;
                    })
                    .await
                {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_ExpComp on/off: 04 3E 02 (on) | 03 (off -> reset to 0)
            [0x04, 0x3E, p] if *p == 0x02 || *p == 0x03 => {
                let res = if *p == 0x03 {
                    camera.update_config(|c| c.exposure_compensation_level = 0).await.map(|_| ())
                } else {
                    Ok(())
                };
                match res {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_ExpComp step: 04 0E 00 (reset) | 02 (up) | 03 (down)
            [0x04, 0x0E, p] if matches!(*p, 0x00 | 0x02 | 0x03) => {
                let res = camera
                    .update_config(|c| match *p {
                        0x00 => c.exposure_compensation_level = 0,
                        0x02 => c.exposure_compensation_level = (c.exposure_compensation_level + 1).min(7),
                        0x03 => c.exposure_compensation_level = (c.exposure_compensation_level - 1).max(-7),
                        _ => {}
                    })
                    .await;
                match res {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_ExpComp Direct: 04 4E 00 00 0p 0q (0..14 centered at 7)
            [0x04, 0x4E, 0x00, 0x00, p, q] if *p <= 0x0F && *q <= 0x0F => {
                let raw = i64::from((*p << 4) | *q);
                let level = (raw - 7).clamp(-7, 7);
                match camera.update_config(|c| c.exposure_compensation_level = level).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_ICR (IR mode): 04 01 02 (on) | 03 (off)
            [0x04, 0x01, p] if *p == 0x02 || *p == 0x03 => {
                let on = *p == 0x02;
                match camera.update_config(|c| c.ir_mode_on = on).await {
                    Ok(_) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            // CAM_Display (OSD off): 04 15 03
            [0x04, 0x15, 0x03] => match camera.osd_clear().await {
                Ok(()) => (Self::ack_and_complete(addr), false),
                Err(_) => (Self::err_not_executable(addr), false),
            },

            // CAM_Tally (Call LED): 7E 01 0A 00 02 (on) | 03 (off)
            [0x7E, 0x01, 0x0A, 0x00, p] if *p == 0x02 || *p == 0x03 => {
                let led = if *p == 0x02 { CallLed::On } else { CallLed::Off };
                match camera.set_call_led(led).await {
                    Ok(()) => (Self::ack_and_complete(addr), false),
                    Err(_) => (Self::err_not_executable(addr), false),
                }
            }

            _ => (Self::err_syntax(addr), false),
        }
    }

    async fn handle_inquiry(&self, addr: u8, camera: &DoricClient, body: &[u8]) -> Vec<Vec<u8>> {
        let h = Self::reply_header(addr);
        match body {
            // Pan-Tilt Position Inquiry: 06 12
            [0x06, 0x12] => {
                let _ = camera.refresh_position().await;
                let st = camera.state().await;
                let (pan_n, tilt_n, _, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vp = (pan_n * self.ranges.pan_max as f64).round() as i16;
                let vt = (tilt_n * self.ranges.tilt_max as f64).round() as i16;
                let mut r = vec![h, 0x50];
                r.extend_from_slice(&nibbles(vp as u16));
                r.extend_from_slice(&nibbles(vt as u16));
                r.push(0xFF);
                vec![r]
            }

            // Zoom Position Inquiry: 04 47
            [0x04, 0x47] => {
                let _ = camera.refresh_position().await;
                let st = camera.state().await;
                let (_, _, zoom_u, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vz = (zoom_u * self.ranges.zoom_max as f64).round() as u16;
                let mut r = vec![h, 0x50];
                r.extend_from_slice(&nibbles(vz));
                r.push(0xFF);
                vec![r]
            }

            // Focus Position Inquiry: 04 48
            [0x04, 0x48] => {
                let _ = camera.refresh_position().await;
                let st = camera.state().await;
                let (_, _, _, focus_u) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vf = (self.ranges.focus_min as f64
                    + focus_u * (self.ranges.focus_max as f64 - self.ranges.focus_min as f64))
                    .round() as u16;
                let mut r = vec![h, 0x50];
                r.extend_from_slice(&nibbles(vf));
                r.push(0xFF);
                vec![r]
            }

            // Focus Mode Inquiry: 04 38
            [0x04, 0x38] => {
                let af = *self.autofocus.lock().await.get(&addr).unwrap_or(&true);
                vec![vec![h, 0x50, if af { 0x02 } else { 0x03 }, 0xFF]]
            }

            // Power Inquiry: 04 00
            [0x04, 0x00] => {
                let _ = camera.refresh_status().await;
                let powered = camera.state().await.status.map(|s| s.powered).unwrap_or(true);
                vec![vec![h, 0x50, if powered { 0x02 } else { 0x03 }, 0xFF]]
            }

            // Imaging inquiries
            [0x04, 0x66] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.flip_mode == 0 { 0x02 } else { 0x03 }, 0xFF]]
            }
            [0x04, 0x61] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.mirror_mode == 0 { 0x02 } else { 0x03 }, 0xFF]]
            }
            [0x04, 0x33] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.backlight_on { 0x02 } else { 0x03 }, 0xFF]]
            }
            [0x04, 0x35] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.whitebalance_auto { 0x00 } else { 0x05 }, 0xFF]]
            }
            [0x04, 0x39] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.brightness_auto { 0x00 } else { 0x03 }, 0xFF]]
            }
            [0x04, 0x01] => {
                let cfg = camera.state().await.config;
                vec![vec![h, 0x50, if cfg.ir_mode_on { 0x02 } else { 0x03 }, 0xFF]]
            }
            [0x04, 0x4E] => {
                let raw = (camera.state().await.config.exposure_compensation_level + 7).clamp(0, 14) as u8;
                vec![vec![h, 0x50, 0x00, 0x00, (raw >> 4) & 0x0F, raw & 0x0F, 0xFF]]
            }

            // CAM_VersionInq: 00 02
            [0x00, 0x02] => vec![vec![h, 0x50, 0x00, 0x20, 0x05, 0x00, 0x00, 0x00, 0x02, 0xFF]],

            _ => Self::err_syntax(addr),
        }
    }
}

/// Serve raw TCP VISCA and 8-byte VISCA-over-IP over TCP on `addr`.
pub async fn serve_tcp(addr: SocketAddr, bridge: ViscaBridge) -> Result<()> {
    let listener = TcpListener::bind(addr).await.with_context(|| format!("binding VISCA TCP on {addr}"))?;
    info!("VISCA TCP bridge listening on {addr} (raw VISCA + 8-byte VISCA-over-IP)");
    loop {
        let (stream, peer) = listener.accept().await?;
        let _ = stream.set_nodelay(true);
        let b = bridge.clone();
        tokio::spawn(async move {
            info!("VISCA TCP client connected: {peer}");
            if let Err(e) = handle_tcp_client(stream, b).await {
                debug!("VISCA TCP client {peer} ended: {e}");
            }
            info!("VISCA TCP client disconnected: {peer}");
        });
    }
}

async fn handle_tcp_client(mut stream: TcpStream, bridge: ViscaBridge) -> Result<()> {
    let mut buf = Vec::with_capacity(512);
    let mut tmp = [0u8; 256];
    let mut driving = false;

    loop {
        let n = stream.read(&mut tmp).await?;
        if n == 0 {
            break;
        }
        buf.extend_from_slice(&tmp[..n]);

        while !buf.is_empty() {
            if matches!(buf[0], 0x01 | 0x02) {
                if buf.len() < 8 {
                    break;
                }
                let kind = u16::from_be_bytes([buf[0], buf[1]]);
                let plen = u16::from_be_bytes([buf[2], buf[3]]) as usize;
                let seq = u32::from_be_bytes([buf[4], buf[5], buf[6], buf[7]]);
                if !matches!(kind, VOIP_COMMAND | VOIP_INQUIRY | VOIP_CONTROL) || plen > 64 {
                    buf.remove(0);
                    continue;
                }
                if buf.len() < 8 + plen {
                    break;
                }
                let payload = buf[8..8 + plen].to_vec();
                buf.drain(..8 + plen);
                if kind == VOIP_CONTROL {
                    let reply = voip_wrap(VOIP_CONTROL_REPLY, seq, &[0x01]);
                    stream.write_all(&reply).await?;
                } else {
                    let (replies, is_drive) = bridge.handle_visca(&payload).await;
                    driving = is_drive;
                    for r in replies {
                        stream.write_all(&voip_wrap(VOIP_REPLY, seq, &r)).await?;
                    }
                }
                stream.flush().await?;
                continue;
            }

            if let Some(pos) = buf.iter().position(|&b| b == 0xFF) {
                let msg: Vec<u8> = buf.drain(..=pos).collect();
                let (replies, is_drive) = bridge.handle_visca(&msg).await;
                driving = is_drive;
                for r in replies {
                    stream.write_all(&r).await?;
                }
                stream.flush().await?;
            } else {
                if buf.len() > 256 {
                    buf.clear();
                }
                break;
            }
        }
    }

    if driving {
        bridge.pool().stop_all().await;
    }
    Ok(())
}

/// Serve Sony VISCA-over-IP over UDP on `addr` (e.g. `127.0.0.1:52381`).
pub async fn serve_udp(addr: SocketAddr, bridge: ViscaBridge) -> Result<()> {
    let sock = UdpSocket::bind(addr).await.with_context(|| format!("binding VISCA UDP on {addr}"))?;
    info!("VISCA-over-IP UDP bridge listening on {addr}");
    let mut buf = [0u8; 1500];
    loop {
        let (n, peer) = sock.recv_from(&mut buf).await?;
        let Some((kind, seq, payload)) = voip_parse(&buf[..n]) else { continue };
        if kind == VOIP_CONTROL {
            let reply = voip_wrap(VOIP_CONTROL_REPLY, seq, &[0x01]);
            let _ = sock.send_to(&reply, peer).await;
        } else if matches!(kind, VOIP_COMMAND | VOIP_INQUIRY) {
            let (replies, _) = bridge.handle_visca(payload).await;
            for r in replies {
                let _ = sock.send_to(&voip_wrap(VOIP_REPLY, seq, &r), peer).await;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::doric::{
        NamedCamera, SALUTATION, SOFTWARE_UPDATE_OBSERVER_HASH, SOFTWARE_UPDATER_HASH, dec_svar, dec_uvar, enc_bytes, enc_svar,
        enc_uvar, encode_invocation, method, obs,
    };

    async fn spawn_mock_doric() -> (DoricClient, tokio::task::JoinHandle<()>) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let h = tokio::spawn(async move {
            let (mut s, _) = listener.accept().await.unwrap();
            let mut body = Vec::new();
            enc_uvar(2, &mut body);
            enc_bytes(&SOFTWARE_UPDATE_OBSERVER_HASH, &mut body);
            enc_bytes(&[0xd5u8; 32], &mut body);
            enc_uvar(2, &mut body);
            enc_bytes(&SOFTWARE_UPDATER_HASH, &mut body);
            enc_bytes(&[0x28u8; 32], &mut body);
            let mut intro = SALUTATION.to_vec();
            enc_uvar(body.len() as u64, &mut intro);
            intro.extend_from_slice(&body);
            s.write_all(&intro).await.unwrap();

            let mut client_intro = vec![0u8; intro.len()];
            s.read_exact(&mut client_intro).await.unwrap();

            let (mut pan, mut tilt, mut zoom, mut focus) = (0i64, 0i64, 4128i64, 4200i64);
            let mut rx = Vec::new();
            let mut tmp = [0u8; 256];
            loop {
                match s.read(&mut tmp).await {
                    Ok(0) | Err(_) => break,
                    Ok(n) => rx.extend_from_slice(&tmp[..n]),
                }
                while let Ok(Some((fl, hdr))) = dec_uvar(&rx) {
                    let fl = fl as usize;
                    if rx.len() < hdr + fl {
                        break;
                    }
                    let b = rx[hdr..hdr + fl].to_vec();
                    rx.drain(..hdr + fl);
                    let (svc, u1) = dec_uvar(&b).unwrap().unwrap();
                    let (_oid, u2) = dec_uvar(&b[u1..]).unwrap().unwrap();
                    let (mid, u3) = dec_uvar(&b[u1 + u2..]).unwrap().unwrap();
                    let p = &b[u1 + u2 + u3..];
                    if svc == 0 {
                        let mut sp = Vec::new();
                        enc_bytes(b"PrecisionHD 1080p 10X", &mut sp);
                        let _ = s.write_all(&encode_invocation(0, 1, 1, &sp)).await;
                        continue;
                    }
                    match mid {
                        method::GET_CAPABILITIES => {
                            let mut cp = Vec::new();
                            for v in [85, -3600, 3600, -650, 650, 4128, 14864, 4096, 4890] {
                                enc_svar(v, &mut cp);
                            }
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_CAPABILITIES, &cp)).await;
                        }
                        method::GET_STATUS => {
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_STATUS, &[0, 0, 1, 1, 0])).await;
                        }
                        method::GET_POSITION => {
                            let mut pp = Vec::new();
                            for v in [pan, tilt, zoom, focus] {
                                enc_svar(v, &mut pp);
                            }
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_POSITION, &pp)).await;
                        }
                        method::CONFIGURE => {
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_CONFIG_COMPLETE, &[])).await;
                        }
                        method::SET_PTZF => {
                            let mut o = 0;
                            let (pv, u) = dec_svar(&p[o..]).unwrap().unwrap();
                            o += u;
                            if p[o] != 0 { pan = pv; }
                            o += 1;
                            let (tv, u) = dec_svar(&p[o..]).unwrap().unwrap();
                            o += u;
                            if p[o] != 0 { tilt = tv; }
                            o += 1;
                            let (zv, u) = dec_svar(&p[o..]).unwrap().unwrap();
                            o += u;
                            if p[o] != 0 { zoom = zv; }
                            o += 1;
                            let (fv, u) = dec_svar(&p[o..]).unwrap().unwrap();
                            o += u;
                            if p[o] != 0 { focus = fv; }
                        }
                        _ => {}
                    }
                }
            }
        });
        let stream = TcpStream::connect(addr).await.unwrap();
        let client = DoricClient::from_io(stream, "mock".into()).await.unwrap();
        (client, h)
    }

    #[tokio::test]
    async fn multi_camera_visca_addressing_and_imaging() {
        let (cam1, _h1) = spawn_mock_doric().await;
        let (cam2, _h2) = spawn_mock_doric().await;
        let pool = CameraPool::from_cameras(vec![
            NamedCamera { id: 1, name: "left".into(), client: cam1.clone() },
            NamedCamera { id: 2, name: "right".into(), client: cam2.clone() },
        ])
        .unwrap();
        let presets = Arc::new(Mutex::new(PresetStore::load(None)));
        let bridge = ViscaBridge::new(pool, ViscaRanges::default(), presets);

        // Move cam1 (0x81) to pan=+1224, cam2 (0x82) to pan=-1224.
        let mut c1 = vec![0x81, 0x01, 0x06, 0x02, 0x10, 0x10];
        c1.extend_from_slice(&nibbles(1224u16));
        c1.extend_from_slice(&nibbles(0u16));
        c1.push(0xFF);
        let (r1, _) = bridge.handle_visca(&c1).await;
        assert_eq!(r1, vec![vec![0x90, 0x41, 0xFF], vec![0x90, 0x51, 0xFF]]);

        let mut c2 = vec![0x82, 0x01, 0x06, 0x02, 0x10, 0x10];
        c2.extend_from_slice(&nibbles((-1224i16) as u16));
        c2.extend_from_slice(&nibbles(0u16));
        c2.push(0xFF);
        let (r2, _) = bridge.handle_visca(&c2).await;
        assert_eq!(r2, vec![vec![0xA0, 0x41, 0xFF], vec![0xA0, 0x51, 0xFF]]);

        // Inquire cam1 and cam2 independently.
        let (q1, _) = bridge.handle_visca(&[0x81, 0x09, 0x06, 0x12, 0xFF]).await;
        let (q2, _) = bridge.handle_visca(&[0x82, 0x09, 0x06, 0x12, 0xFF]).await;
        assert_eq!(q1[0][0], 0x90);
        assert_eq!(q2[0][0], 0xA0);
        assert!((from_nibbles(&q1[0][2..6]).unwrap() as i16 - 1224).abs() <= 2);
        assert!((from_nibbles(&q2[0][2..6]).unwrap() as i16 + 1224).abs() <= 2);

        // Imaging commands on cam2: flip ON (04 66 02), backlight ON (04 33 02), ICR OFF (04 01 03).
        bridge.handle_visca(&[0x82, 0x01, 0x04, 0x66, 0x02, 0xFF]).await;
        bridge.handle_visca(&[0x82, 0x01, 0x04, 0x33, 0x02, 0xFF]).await;
        bridge.handle_visca(&[0x82, 0x01, 0x04, 0x01, 0x03, 0xFF]).await;
        let cfg2 = cam2.state().await.config;
        assert_eq!(cfg2.flip_mode, 0);
        assert!(cfg2.backlight_on);
        assert!(!cfg2.ir_mode_on);
        // Inquiry flip on cam2 -> A0 50 02 FF
        let (qf, _) = bridge.handle_visca(&[0x82, 0x09, 0x04, 0x66, 0xFF]).await;
        assert_eq!(qf, vec![vec![0xA0, 0x50, 0x02, 0xFF]]);

        // Broadcast home (0x88) recenters both cameras.
        bridge.handle_visca(&[0x88, 0x01, 0x06, 0x04, 0xFF]).await;
        let (q1h, _) = bridge.handle_visca(&[0x81, 0x09, 0x06, 0x12, 0xFF]).await;
        let (q2h, _) = bridge.handle_visca(&[0x82, 0x09, 0x06, 0x12, 0xFF]).await;
        assert_eq!(from_nibbles(&q1h[0][2..6]).unwrap() as i16, 0);
        assert_eq!(from_nibbles(&q2h[0][2..6]).unwrap() as i16, 0);

        cam1.close().await;
        cam2.close().await;
    }
}
