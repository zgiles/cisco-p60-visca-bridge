//! VISCA-TCP and VISCA-over-IP (UDP) bridge server backed by `DoricClient`.
//!
//! TCP clients are auto-detected per packet:
//! * **Raw TCP VISCA**: `8x ... FF` (PTZOptics, OBS VISCA, standard TCP VISCA controllers)
//! * **VISCA-over-IP over TCP**: Sony 8-byte header (`01 00/01 10/02 00`, length, seq)
//!
//! Optional UDP listener speaks standard Sony VISCA-over-IP (default port 52381).

use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::{Context, Result};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream, UdpSocket};
use tokio::sync::Mutex;
use tracing::{debug, info, warn};

use crate::doric::{DoricClient, NativePosition};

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

pub struct PresetStore {
    path: Option<PathBuf>,
    map: BTreeMap<u8, NativePosition>,
}

impl PresetStore {
    pub fn load(path: Option<PathBuf>) -> Self {
        let map = path
            .as_ref()
            .and_then(|p| std::fs::read(p).ok())
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default();
        Self { path, map }
    }

    pub fn save_preset(&mut self, n: u8, pos: NativePosition) {
        self.map.insert(n, pos);
        self.flush();
    }

    pub fn remove_preset(&mut self, n: u8) {
        self.map.remove(&n);
        self.flush();
    }

    pub fn get(&self, n: u8) -> Option<NativePosition> {
        self.map.get(&n).copied()
    }

    pub fn list(&self) -> Vec<u8> {
        self.map.keys().copied().collect()
    }

    fn flush(&self) {
        let Some(p) = &self.path else { return };
        if let Some(parent) = p.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        if let Ok(json) = serde_json::to_vec_pretty(&self.map)
            && let Err(e) = std::fs::write(p, json)
        {
            warn!("failed to write presets to {}: {e}", p.display());
        }
    }
}

/// Shared VISCA-to-DORIC translator.
#[derive(Clone)]
pub struct ViscaBridge {
    camera: DoricClient,
    ranges: ViscaRanges,
    presets: Arc<Mutex<PresetStore>>,
    autofocus: Arc<Mutex<bool>>,
}

impl ViscaBridge {
    pub fn new(camera: DoricClient, ranges: ViscaRanges, presets_file: Option<PathBuf>) -> Self {
        Self {
            camera,
            ranges,
            presets: Arc::new(Mutex::new(PresetStore::load(presets_file))),
            autofocus: Arc::new(Mutex::new(true)),
        }
    }

    pub fn camera(&self) -> &DoricClient {
        &self.camera
    }

    fn ack_and_complete() -> Vec<Vec<u8>> {
        vec![vec![0x90, 0x41, 0xFF], vec![0x90, 0x51, 0xFF]]
    }

    fn err_syntax() -> Vec<Vec<u8>> {
        vec![vec![0x90, 0x60, 0x02, 0xFF]]
    }

    fn err_not_executable() -> Vec<Vec<u8>> {
        vec![vec![0x90, 0x61, 0x41, 0xFF]]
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
            return (Self::err_syntax(), false);
        }

        // Broadcast address set: 88 30 01 FF
        if msg == [0x88, 0x30, 0x01, 0xFF] {
            return (vec![vec![0x88, 0x30, 0x02, 0xFF]], false);
        }
        // IF_Clear: 8x 01 00 01 FF
        if msg.len() == 5 && msg[1..4] == [0x01, 0x00, 0x01] {
            return (vec![vec![0x90, 0x50, 0xFF]], false);
        }
        // Command cancel: 8x 2y FF
        if msg.len() == 3 && (msg[1] & 0xF0) == 0x20 {
            let _ = self.camera.stop_all().await;
            return (vec![vec![0x90, 0x60 | (msg[1] & 0x0F), 0x04, 0xFF]], false);
        }

        match msg[1] {
            0x01 => self.handle_command(&msg[2..msg.len() - 1]).await,
            0x09 => (self.handle_inquiry(&msg[2..msg.len() - 1]).await, false),
            _ => (Self::err_syntax(), false),
        }
    }

    async fn handle_command(&self, body: &[u8]) -> (Vec<Vec<u8>>, bool) {
        match body {
            // Pan-Tilt Drive: 06 01 vv ww pp tt
            [0x06, 0x01, vv, ww, pp, tt] => {
                let pdir = match pp {
                    0x01 => -1i8, // left
                    0x02 => 1i8,  // right
                    0x03 => 0i8,  // stop
                    _ => return (Self::err_syntax(), false),
                };
                let tdir = match tt {
                    0x01 => 1i8,  // up
                    0x02 => -1i8, // down
                    0x03 => 0i8,  // stop
                    _ => return (Self::err_syntax(), false),
                };
                let ps = self.map_pt_speed(*vv, 0x18);
                let ts = self.map_pt_speed(*ww, 0x14);
                match self.camera.drive_pt(pdir, tdir, ps, ts).await {
                    Ok(()) => (Self::ack_and_complete(), pdir != 0 || tdir != 0),
                    Err(e) => {
                        warn!("DORIC drive_pt failed: {e}");
                        (Self::err_not_executable(), false)
                    }
                }
            }

            // Pan-Tilt Absolute (4-nibble): 06 02 vv ww p0 p1 p2 p3 t0 t1 t2 t3
            [0x06, 0x02, _vv, _ww, p0, p1, p2, p3, t0, t1, t2, t3] => {
                let (Some(p), Some(t)) = (from_nibbles(&[*p0, *p1, *p2, *p3]), from_nibbles(&[*t0, *t1, *t2, *t3])) else {
                    return (Self::err_syntax(), false);
                };
                let pan_norm = (p as i16 as f64 / self.ranges.pan_max as f64).clamp(-1.0, 1.0);
                let tilt_norm = (t as i16 as f64 / self.ranges.tilt_max as f64).clamp(-1.0, 1.0);
                match self.camera.goto_norm(Some(pan_norm), Some(tilt_norm), None).await {
                    Ok(()) => (Self::ack_and_complete(), false),
                    Err(_) => (Self::err_not_executable(), false),
                }
            }

            // Pan-Tilt Relative (4-nibble): 06 03 vv ww p0 p1 p2 p3 t0 t1 t2 t3
            [0x06, 0x03, _vv, _ww, p0, p1, p2, p3, t0, t1, t2, t3] => {
                let (Some(dp), Some(dt)) = (from_nibbles(&[*p0, *p1, *p2, *p3]), from_nibbles(&[*t0, *t1, *t2, *t3])) else {
                    return (Self::err_syntax(), false);
                };
                let st = self.camera.state().await;
                let (cur_p, cur_t, _, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let np = (cur_p + (dp as i16 as f64 / self.ranges.pan_max as f64)).clamp(-1.0, 1.0);
                let nt = (cur_t + (dt as i16 as f64 / self.ranges.tilt_max as f64)).clamp(-1.0, 1.0);
                match self.camera.goto_norm(Some(np), Some(nt), None).await {
                    Ok(()) => (Self::ack_and_complete(), false),
                    Err(_) => (Self::err_not_executable(), false),
                }
            }

            // Pan-Tilt Home / Reset: 06 04 | 06 05
            [0x06, 0x04] | [0x06, 0x05] => match self.camera.home(false).await {
                Ok(()) => (Self::ack_and_complete(), false),
                Err(_) => (Self::err_not_executable(), false),
            },

            // Zoom Drive: 04 07 xx
            [0x04, 0x07, code] => {
                let (dir, spd) = match *code {
                    0x00 => (0i8, 1),
                    0x02 => (1i8, self.map_zoom_speed(3)),
                    0x03 => (-1i8, self.map_zoom_speed(3)),
                    c if (0x20..=0x27).contains(&c) => (1i8, self.map_zoom_speed(c & 0x07)),
                    c if (0x30..=0x37).contains(&c) => (-1i8, self.map_zoom_speed(c & 0x07)),
                    _ => return (Self::err_syntax(), false),
                };
                match self.camera.drive_zoom(dir, spd).await {
                    Ok(()) => (Self::ack_and_complete(), dir != 0),
                    Err(_) => (Self::err_not_executable(), false),
                }
            }

            // Zoom Direct: 04 47 z0 z1 z2 z3
            [0x04, 0x47, z0, z1, z2, z3] => {
                let Some(z) = from_nibbles(&[*z0, *z1, *z2, *z3]) else { return (Self::err_syntax(), false) };
                let u = (z as f64 / self.ranges.zoom_max as f64).clamp(0.0, 1.0);
                match self.camera.goto_norm(None, None, Some(u)).await {
                    Ok(()) => (Self::ack_and_complete(), false),
                    Err(_) => (Self::err_not_executable(), false),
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
                    _ => return (Self::err_syntax(), false),
                };
                match self.camera.drive_focus(dir, spd).await {
                    Ok(()) => (Self::ack_and_complete(), dir != 0),
                    Err(_) => (Self::err_not_executable(), false),
                }
            }

            // Focus Auto / Manual / Toggle: 04 38 02|03|10
            [0x04, 0x38, mode] => {
                let on = match *mode {
                    0x02 => true,
                    0x03 => false,
                    0x10 => !*self.autofocus.lock().await,
                    _ => return (Self::err_syntax(), false),
                };
                *self.autofocus.lock().await = on;
                if on {
                    let _ = self.camera.focus_auto().await;
                }
                (Self::ack_and_complete(), false)
            }

            // Focus One-Push: 04 18 01
            [0x04, 0x18, 0x01] => match self.camera.focus_auto().await {
                Ok(()) => (Self::ack_and_complete(), false),
                Err(_) => (Self::err_not_executable(), false),
            },

            // Focus Direct: 04 48 f0 f1 f2 f3
            [0x04, 0x48, f0, f1, f2, f3] => {
                let Some(f) = from_nibbles(&[*f0, *f1, *f2, *f3]) else { return (Self::err_syntax(), false) };
                let u = ((f as f64 - self.ranges.focus_min as f64)
                    / (self.ranges.focus_max as f64 - self.ranges.focus_min as f64))
                    .clamp(0.0, 1.0);
                let caps = self.camera.state().await.caps;
                let native_f = caps.focus.dev_of_unit(u);
                *self.autofocus.lock().await = false;
                match self.camera.set_ptzf(None, None, None, Some(native_f)).await {
                    Ok(()) => (Self::ack_and_complete(), false),
                    Err(_) => (Self::err_not_executable(), false),
                }
            }

            // Memory Preset: 04 3F op n (0=reset, 1=set, 2=recall)
            [0x04, 0x3F, op, n] => match *op {
                0x00 => {
                    self.presets.lock().await.remove_preset(*n);
                    (Self::ack_and_complete(), false)
                }
                0x01 => match self.camera.refresh_position().await {
                    Ok(pos) => {
                        self.presets.lock().await.save_preset(*n, pos);
                        (Self::ack_and_complete(), false)
                    }
                    Err(_) => (Self::err_not_executable(), false),
                },
                0x02 => {
                    let pos = self.presets.lock().await.get(*n);
                    let Some(pos) = pos else { return (Self::err_not_executable(), false) };
                    match self.camera.set_ptzf(Some(pos.pan), Some(pos.tilt), Some(pos.zoom), None).await {
                        Ok(()) => (Self::ack_and_complete(), false),
                        Err(_) => (Self::err_not_executable(), false),
                    }
                }
                _ => (Self::err_syntax(), false),
            },

            // Power: 04 00 02 (on) | 03 (standby)
            [0x04, 0x00, p] if *p == 0x02 || *p == 0x03 => match self.camera.power(*p == 0x02).await {
                Ok(()) => (Self::ack_and_complete(), false),
                Err(_) => (Self::err_not_executable(), false),
            },

            _ => (Self::err_syntax(), false),
        }
    }

    async fn handle_inquiry(&self, body: &[u8]) -> Vec<Vec<u8>> {
        match body {
            // Pan-Tilt Position Inquiry: 06 12
            [0x06, 0x12] => {
                let _ = self.camera.refresh_position().await;
                let st = self.camera.state().await;
                let (pan_n, tilt_n, _, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vp = (pan_n * self.ranges.pan_max as f64).round() as i16;
                let vt = (tilt_n * self.ranges.tilt_max as f64).round() as i16;
                let mut r = vec![0x90, 0x50];
                r.extend_from_slice(&nibbles(vp as u16));
                r.extend_from_slice(&nibbles(vt as u16));
                r.push(0xFF);
                vec![r]
            }

            // Zoom Position Inquiry: 04 47
            [0x04, 0x47] => {
                let _ = self.camera.refresh_position().await;
                let st = self.camera.state().await;
                let (_, _, zoom_u, _) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vz = (zoom_u * self.ranges.zoom_max as f64).round() as u16;
                let mut r = vec![0x90, 0x50];
                r.extend_from_slice(&nibbles(vz));
                r.push(0xFF);
                vec![r]
            }

            // Focus Position Inquiry: 04 48
            [0x04, 0x48] => {
                let _ = self.camera.refresh_position().await;
                let st = self.camera.state().await;
                let (_, _, _, focus_u) = st.norm_position().unwrap_or((0.0, 0.0, 0.0, 0.0));
                let vf = (self.ranges.focus_min as f64
                    + focus_u * (self.ranges.focus_max as f64 - self.ranges.focus_min as f64))
                    .round() as u16;
                let mut r = vec![0x90, 0x50];
                r.extend_from_slice(&nibbles(vf));
                r.push(0xFF);
                vec![r]
            }

            // Focus Mode Inquiry: 04 38
            [0x04, 0x38] => {
                let af = *self.autofocus.lock().await;
                vec![vec![0x90, 0x50, if af { 0x02 } else { 0x03 }, 0xFF]]
            }

            // Power Inquiry: 04 00
            [0x04, 0x00] => {
                let _ = self.camera.refresh_status().await;
                let powered = self.camera.state().await.status.map(|s| s.powered).unwrap_or(true);
                vec![vec![0x90, 0x50, if powered { 0x02 } else { 0x03 }, 0xFF]]
            }

            // CAM_VersionInq: 00 02
            [0x00, 0x02] => vec![vec![0x90, 0x50, 0x00, 0x20, 0x05, 0x00, 0x00, 0x00, 0x02, 0xFF]],

            _ => Self::err_syntax(),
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
            // Detect 8-byte Sony VISCA-over-IP header (starts with 0x01 or 0x02).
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

            // Raw VISCA frame terminated by 0xFF.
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
        let _ = bridge.camera().stop_all().await;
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
        SALUTATION, SOFTWARE_UPDATE_OBSERVER_HASH, SOFTWARE_UPDATER_HASH, dec_svar, dec_uvar, enc_bytes, enc_svar, enc_uvar,
        encode_invocation, method, obs,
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
    async fn visca_abs_zoom_presets_and_inquiries() {
        let (cam, _h) = spawn_mock_doric().await;
        let bridge = ViscaBridge::new(cam.clone(), ViscaRanges::default(), None);

        // Absolute pan=+1224 (half right), tilt=-600 (half down)
        let mut cmd = vec![0x81, 0x01, 0x06, 0x02, 0x10, 0x10];
        cmd.extend_from_slice(&nibbles(1224u16));
        cmd.extend_from_slice(&nibbles((-600i16) as u16));
        cmd.push(0xFF);
        let (r, _) = bridge.handle_visca(&cmd).await;
        assert_eq!(r, vec![vec![0x90, 0x41, 0xFF], vec![0x90, 0x51, 0xFF]]);

        // Zoom direct = 0x2000 (50%)
        let mut zcmd = vec![0x81, 0x01, 0x04, 0x47];
        zcmd.extend_from_slice(&nibbles(0x2000));
        zcmd.push(0xFF);
        bridge.handle_visca(&zcmd).await;

        // Inquiry PT -> should read back ~1224, ~-600
        let (inq, _) = bridge.handle_visca(&[0x81, 0x09, 0x06, 0x12, 0xFF]).await;
        let p = from_nibbles(&inq[0][2..6]).unwrap() as i16;
        let t = from_nibbles(&inq[0][6..10]).unwrap() as i16;
        assert!((p - 1224).abs() <= 2, "pan={p}");
        assert!((t + 600).abs() <= 2, "tilt={t}");

        // Save preset 3, go home, recall preset 3
        bridge.handle_visca(&[0x81, 0x01, 0x04, 0x3F, 0x01, 0x03, 0xFF]).await;
        bridge.handle_visca(&[0x81, 0x01, 0x06, 0x04, 0xFF]).await;
        let (inq_home, _) = bridge.handle_visca(&[0x81, 0x09, 0x06, 0x12, 0xFF]).await;
        assert_eq!(from_nibbles(&inq_home[0][2..6]).unwrap() as i16, 0);

        bridge.handle_visca(&[0x81, 0x01, 0x04, 0x3F, 0x02, 0x03, 0xFF]).await;
        let (inq_rec, _) = bridge.handle_visca(&[0x81, 0x09, 0x06, 0x12, 0xFF]).await;
        let p2 = from_nibbles(&inq_rec[0][2..6]).unwrap() as i16;
        assert!((p2 - 1224).abs() <= 2, "recalled pan={p2}");

        cam.close().await;
    }
}
