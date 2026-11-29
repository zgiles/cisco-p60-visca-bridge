//! Async Cisco TelePresence Precision 60 (TTC8-07 / Halley) DORIC client.
//!
//! Connects over TLS 1.2 to TCP port 13496, reads the camera's 143-byte
//! `DORIC\n\x1b` type introduction first, and mirrors the swapped
//! `(cam_rx, cam_tx)` interface hash sets back. Because the hashes are
//! negotiated dynamically, this works across Precision 60 firmware revisions
//! without codec pairing or reflashing.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result, bail};
use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::{ClientConfig, DigitallySignedStruct, SignatureScheme};
use rustls_pki_types::{CertificateDer, ServerName, UnixTime};
use serde::{Deserialize, Serialize};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt, WriteHalf};
use tokio::net::{TcpStream, UdpSocket};
use tokio::sync::{Mutex, Notify, RwLock};
use tokio_rustls::TlsConnector;
use tracing::{debug, warn};

pub const DEFAULT_PORT: u16 = 13496;
pub const NOD_PORT: u16 = 13491;
pub const SALUTATION: &[u8; 7] = b"DORIC\n\x1b";

/// Known `SoftwareUpdater` interface hash (stable across observed P60 builds).
pub const SOFTWARE_UPDATER_HASH: [u8; 32] = [
    0x14, 0x21, 0x76, 0x35, 0x8c, 0x1e, 0xf0, 0x69, 0xce, 0xd2, 0x7b, 0xe3, 0xc1, 0xd7, 0x96, 0x92,
    0x97, 0x37, 0xdb, 0xb5, 0x6b, 0x47, 0x9a, 0x29, 0xfc, 0xea, 0x1b, 0xe6, 0x20, 0x0b, 0xcc, 0xfb,
];

/// Known `SoftwareUpdateObserver` interface hash (stable across observed P60 builds).
pub const SOFTWARE_UPDATE_OBSERVER_HASH: [u8; 32] = [
    0x9b, 0xab, 0x1c, 0x04, 0xb4, 0xbb, 0x64, 0xfd, 0x14, 0x21, 0x0e, 0x47, 0x56, 0x1c, 0x87, 0xca,
    0x88, 0xd2, 0x51, 0xed, 0xe3, 0x73, 0xfe, 0x95, 0x64, 0x52, 0xe7, 0x29, 0xe3, 0x14, 0x09, 0x2c,
];

/// `HalleyController` method IDs (client -> camera).
pub mod method {
    pub const SUBSCRIBE: u64 = 0x01;
    pub const PAN_TILT_OPTICAL_DIGITAL: u64 = 0x02;
    pub const SET_FOCUS_DISTANCE: u64 = 0x04;
    pub const HUNTER_CROP: u64 = 0x05;
    pub const ENABLE_HUNTER_MODE: u64 = 0x06;
    pub const DISABLE_HUNTER_MODE: u64 = 0x07;
    pub const OSD_SHOW_TEXT: u64 = 0x08;
    pub const OSD_DRAW_SQUARE: u64 = 0x09;
    pub const OSD_CLEAR: u64 = 0x0a;
    pub const SET_SYSTEM_LED: u64 = 0x0b;
    pub const SET_CALL_LED: u64 = 0x0c;
    pub const ENABLE_SPEAKERTRACK: u64 = 0x0e;
    pub const DISABLE_SPEAKERTRACK: u64 = 0x0f;
    pub const START_FACE_DETECTION: u64 = 0x10;
    pub const REBOOT: u64 = 0x11;
    pub const CONFIGURE: u64 = 0x12;
    pub const SET_PTZF: u64 = 0x13;
    pub const GET_STATUS: u64 = 0x14;
    pub const GET_POSITION: u64 = 0x15;
    pub const GET_CAPABILITIES: u64 = 0x16;
    pub const RAMP_LEFT: u64 = 0x17;
    pub const RAMP_RIGHT: u64 = 0x18;
    pub const RAMP_UP: u64 = 0x19;
    pub const RAMP_DOWN: u64 = 0x1a;
    pub const RAMP_UP_LEFT: u64 = 0x1b;
    pub const RAMP_UP_RIGHT: u64 = 0x1c;
    pub const RAMP_DOWN_LEFT: u64 = 0x1d;
    pub const RAMP_DOWN_RIGHT: u64 = 0x1e;
    pub const RAMP_PT_STOP: u64 = 0x1f;
    pub const RAMP_ZOOM_IN: u64 = 0x21;
    pub const RAMP_ZOOM_OUT: u64 = 0x22;
    pub const RAMP_ZOOM_STOP: u64 = 0x23;
    pub const FOCUS_NEAR: u64 = 0x25;
    pub const FOCUS_FAR: u64 = 0x26;
    pub const FOCUS_STOP: u64 = 0x27;
    pub const FOCUS_TRIGGER_AUTO: u64 = 0x29;
    pub const POWER_ON: u64 = 0x2b;
    pub const POWER_OFF: u64 = 0x2c;
}

/// `HalleyObserver` callback method IDs (camera -> client).
pub mod obs {
    pub const ON_FACES: u64 = 0x04;
    pub const ON_MOTION_REPORT: u64 = 0x06;
    pub const ON_CONFIG_COMPLETE: u64 = 0x08;
    pub const ON_STATUS: u64 = 0x09;
    pub const ON_POSITION: u64 = 0x0a;
    pub const ON_CAPABILITIES: u64 = 0x0b;
    pub const ON_VIDEO_FORMAT: u64 = 0x0d;
}

const OBJECT_ID: u64 = 1;
const OBSERVER_OBJECT_ID: u64 = 1;
const MAX_FRAME_LEN: usize = 1024 * 1024;
pub const MOTION_GRID_COLS: usize = 28;
pub const MOTION_GRID_ROWS: usize = 15;

// ------------------------------------------------------------------ wire codec

/// Unsigned big-endian base-128 varint (`UVARINT_BE`).
pub fn enc_uvar(mut v: u64, out: &mut Vec<u8>) {
    let mut tmp = [0u8; 10];
    let mut n = 0usize;
    tmp[n] = (v & 0x7F) as u8;
    n += 1;
    v >>= 7;
    while v > 0 {
        tmp[n] = ((v & 0x7F) as u8) | 0x80;
        n += 1;
        v >>= 7;
    }
    for i in (0..n).rev() {
        out.push(tmp[i]);
    }
}

/// Decode `UVARINT_BE`. Returns `Ok(None)` if truncated.
pub fn dec_uvar(buf: &[u8]) -> Result<Option<(u64, usize)>> {
    let mut v = 0u64;
    for (i, &b) in buf.iter().enumerate() {
        if i >= 10 {
            bail!("DORIC uvarint exceeds 10 bytes");
        }
        v = (v << 7) | u64::from(b & 0x7F);
        if b & 0x80 == 0 {
            return Ok(Some((v, i + 1)));
        }
    }
    Ok(None)
}

/// Signed sign-magnitude big-endian base-128 varint (`SVARINT_SM_BE`).
pub fn enc_svar(v: i64, out: &mut Vec<u8>) {
    let neg = v < 0;
    let mut m = v.unsigned_abs();
    let sign = if neg { 0x40u8 } else { 0x00u8 };
    if m < 64 {
        out.push(sign | (m as u8));
        return;
    }
    let mut tail = [0u8; 10];
    let mut n = 0usize;
    while m >= 64 {
        tail[n] = (m & 0x7F) as u8;
        n += 1;
        m >>= 7;
    }
    out.push(0x80 | sign | (m as u8));
    for i in (0..n).rev() {
        let b = tail[i];
        out.push(if i == 0 { b } else { 0x80 | b });
    }
}

/// Decode `SVARINT_SM_BE`. Returns `Ok(None)` if truncated.
pub fn dec_svar(buf: &[u8]) -> Result<Option<(i64, usize)>> {
    let Some(&first) = buf.first() else { return Ok(None) };
    let neg = (first & 0x40) != 0;
    let mut mag = u64::from(first & 0x3F);
    let mut idx = 1usize;
    let mut cont = (first & 0x80) != 0;
    while cont {
        if idx >= 10 {
            bail!("DORIC svarint exceeds 10 bytes");
        }
        let Some(&b) = buf.get(idx) else { return Ok(None) };
        idx += 1;
        mag = (mag << 7) | u64::from(b & 0x7F);
        cont = (b & 0x80) != 0;
    }
    let val = if neg { -(mag as i64) } else { mag as i64 };
    Ok(Some((val, idx)))
}

pub fn enc_bytes(b: &[u8], out: &mut Vec<u8>) {
    enc_uvar(b.len() as u64, out);
    out.extend_from_slice(b);
}

pub fn dec_bytes(buf: &[u8]) -> Result<Option<(&[u8], usize)>> {
    let Some((len, used)) = dec_uvar(buf)? else { return Ok(None) };
    let len = len as usize;
    let Some(end) = used.checked_add(len) else { bail!("DORIC string length overflow") };
    if buf.len() < end {
        return Ok(None);
    }
    Ok(Some((&buf[used..end], end)))
}

fn enc_hash_set(hashes: &[Vec<u8>], out: &mut Vec<u8>) {
    enc_uvar(hashes.len() as u64, out);
    for h in hashes {
        enc_bytes(h, out);
    }
}

fn dec_hash_set(buf: &[u8]) -> Result<(Vec<Vec<u8>>, usize)> {
    let (count, mut off) = dec_uvar(buf)?.context("truncated DORIC hash set count")?;
    if count > 64 {
        bail!("DORIC hash set too large: {count}");
    }
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let (item, used) = dec_bytes(&buf[off..])?.context("truncated DORIC hash entry")?;
        out.push(item.to_vec());
        off += used;
    }
    Ok((out, off))
}

pub fn encode_invocation(svc: u64, obj: u64, method_id: u64, params: &[u8]) -> Vec<u8> {
    let mut body = Vec::with_capacity(3 + params.len());
    enc_uvar(svc, &mut body);
    enc_uvar(obj, &mut body);
    enc_uvar(method_id, &mut body);
    body.extend_from_slice(params);

    let mut frame = Vec::with_capacity(body.len() + 4);
    enc_uvar(body.len() as u64, &mut frame);
    frame.extend_from_slice(&body);
    frame
}

pub fn encode_ptzf(pan: Option<i64>, tilt: Option<i64>, zoom: Option<i64>, focus: Option<i64>) -> Vec<u8> {
    let mut out = Vec::with_capacity(16);
    for v in [pan, tilt, zoom, focus] {
        match v {
            Some(val) => {
                enc_svar(val, &mut out);
                out.push(1);
            }
            None => {
                enc_svar(0, &mut out);
                out.push(0);
            }
        }
    }
    out
}

// --------------------------------------------------------------------- models

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct AxisRange {
    pub min: i64,
    pub max: i64,
}

impl AxisRange {
    pub fn clamp(self, v: i64) -> i64 {
        v.clamp(self.min, self.max)
    }

    pub fn unit_of(self, v: i64) -> f64 {
        if self.max <= self.min {
            return 0.0;
        }
        ((v - self.min) as f64 / (self.max - self.min) as f64).clamp(0.0, 1.0)
    }

    pub fn dev_of_unit(self, u: f64) -> i64 {
        (self.min as f64 + u.clamp(0.0, 1.0) * (self.max - self.min) as f64).round() as i64
    }

    pub fn norm_of(self, v: i64) -> f64 {
        (self.unit_of(v) * 2.0 - 1.0).clamp(-1.0, 1.0)
    }

    pub fn dev_of_norm(self, n: f64) -> i64 {
        self.dev_of_unit((n.clamp(-1.0, 1.0) + 1.0) / 2.0)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraCaps {
    pub camera_id: i64,
    pub serial_number: Option<String>,
    pub software_id: Option<String>,
    pub pan: AxisRange,
    pub tilt: AxisRange,
    pub zoom: AxisRange,
    pub focus: AxisRange,
}

impl Default for CameraCaps {
    fn default() -> Self {
        Self {
            camera_id: 0,
            serial_number: None,
            software_id: None,
            pan: AxisRange { min: -3600, max: 3600 },
            tilt: AxisRange { min: -650, max: 650 },
            zoom: AxisRange { min: 4128, max: 14864 },
            focus: AxisRange { min: 4096, max: 4890 },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct NativePosition {
    pub pan: i64,
    pub tilt: i64,
    pub zoom: i64,
    pub focus: i64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraStatus {
    pub flipped: bool,
    pub mirrored: bool,
    pub focus_mode: u64,
    pub powered: bool,
    pub upside_down: bool,
}

impl Default for CameraStatus {
    fn default() -> Self {
        Self { flipped: false, mirrored: false, focus_mode: 1, powered: true, upside_down: false }
    }
}

/// Full 15-field `CameraConfig` sent to `HalleyController.configure` (`0x12`).
///
/// Enum conventions recovered from Precision 60 firmware:
/// * `mirror_mode` / `flip_mode`: `0 = on`, `1 = off`, `2 = auto`
/// * `power_line_frequency`: `0 = 50 Hz`, `1 = 60 Hz`, `2 = auto`
/// * `focus_mode`: `0 = manual`, `1 = auto`, `3 = continuous`
/// * `video_format`: `1 = 1080p30`, `3 = 1080p60`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CameraConfig {
    pub brightness_auto: bool,
    pub brightness_level: i64,
    pub whitebalance_auto: bool,
    pub whitebalance_level: i64,
    pub focus_mode: u64,
    pub backlight_on: bool,
    pub exposure_compensation_level: i64,
    pub mirror_mode: i64,
    pub flip_mode: i64,
    pub gamma_auto: bool,
    pub gamma_level: i64,
    pub ir_mode_on: bool,
    pub power_line_frequency: i64,
    pub video_format: i64,
    pub reserved: bool,
}

impl Default for CameraConfig {
    fn default() -> Self {
        Self {
            brightness_auto: true,
            brightness_level: 0,
            whitebalance_auto: true,
            whitebalance_level: 0,
            focus_mode: 1,
            backlight_on: false,
            exposure_compensation_level: 0,
            mirror_mode: 2,
            flip_mode: 2,
            gamma_auto: true,
            gamma_level: 0,
            ir_mode_on: true,
            power_line_frequency: 2,
            video_format: 3,
            reserved: false,
        }
    }
}

impl CameraConfig {
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(24);
        out.push(u8::from(self.brightness_auto));
        enc_svar(self.brightness_level, &mut out);
        out.push(u8::from(self.whitebalance_auto));
        enc_svar(self.whitebalance_level, &mut out);
        enc_uvar(self.focus_mode, &mut out);
        out.push(u8::from(self.backlight_on));
        enc_svar(self.exposure_compensation_level, &mut out);
        enc_svar(self.mirror_mode, &mut out);
        enc_svar(self.flip_mode, &mut out);
        out.push(u8::from(self.gamma_auto));
        enc_svar(self.gamma_level, &mut out);
        out.push(u8::from(self.ir_mode_on));
        enc_svar(self.power_line_frequency, &mut out);
        enc_svar(self.video_format, &mut out);
        out.push(u8::from(self.reserved));
        out
    }
}

/// One detected face from `HalleyObserver.on_faces` (`0x04`) in 1920x1080 canvas units.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceDetection {
    pub x: i64,
    pub y: i64,
    pub size: i64,
    pub confidence: i64,
    pub seq: i64,
}

/// Live 28x15 motion grid from `HalleyObserver.on_motion_report` (`0x06`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotionGrid {
    pub cols: usize,
    pub rows: usize,
    pub active_cells: usize,
    pub cells: Vec<bool>,
}

impl MotionGrid {
    pub fn from_cells(cells: Vec<bool>) -> Self {
        let active_cells = cells.iter().filter(|&&b| b).count();
        let (cols, rows) = if cells.len() == MOTION_GRID_COLS * MOTION_GRID_ROWS {
            (MOTION_GRID_COLS, MOTION_GRID_ROWS)
        } else {
            (cells.len(), 1)
        };
        Self { cols, rows, active_cells, cells }
    }

    /// Normalised centroid `(x, y)` in `0.0..=1.0` of active motion cells, if any.
    pub fn centroid(&self) -> Option<(f64, f64)> {
        if self.active_cells == 0 || self.cols == 0 || self.rows == 0 {
            return None;
        }
        let mut sx = 0.0;
        let mut sy = 0.0;
        for (i, &on) in self.cells.iter().enumerate() {
            if on {
                sx += (i % self.cols) as f64 + 0.5;
                sy += (i / self.cols) as f64 + 0.5;
            }
        }
        let n = self.active_cells as f64;
        Some((sx / n / self.cols as f64, sy / n / self.rows as f64))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CallLed {
    On = 0,
    Off = 1,
    Blink = 2,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CameraState {
    pub connected: bool,
    pub target: String,
    pub model: Option<String>,
    pub video_format: Option<i64>,
    pub caps: CameraCaps,
    pub position: Option<NativePosition>,
    pub status: Option<CameraStatus>,
    pub config: CameraConfig,
    pub faces: Vec<FaceDetection>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motion: Option<MotionGrid>,
}

impl CameraState {
    /// Normalised pan (-1 = left, +1 = right), tilt (-1 = down, +1 = up),
    /// zoom (0 = wide, 1 = tele), focus (0..1).
    pub fn norm_position(&self) -> Option<(f64, f64, f64, f64)> {
        let p = self.position?;
        let raw_pan = -self.caps.pan.norm_of(p.pan);
        let pan = if raw_pan == 0.0 { 0.0 } else { raw_pan };
        let tilt = self.caps.tilt.norm_of(p.tilt);
        let zoom = self.caps.zoom.unit_of(p.zoom);
        let focus = self.caps.focus.unit_of(p.focus);
        Some((pan, tilt, zoom, focus))
    }
}

fn dec_n_svars(buf: &[u8], n: usize) -> Result<Vec<i64>> {
    let mut out = Vec::with_capacity(n);
    let mut off = 0usize;
    for _ in 0..n {
        let (v, used) = dec_svar(&buf[off..])?.context("truncated DORIC svarint list")?;
        out.push(v);
        off += used;
    }
    Ok(out)
}

pub fn parse_capabilities(params: &[u8]) -> Result<CameraCaps> {
    if let Ok(Some(c)) = parse_caps_compact(params) {
        return Ok(c);
    }
    let (camera_id, mut off) = dec_svar(params)?.context("capabilities: camera_id")?;
    let (sn, used) = dec_bytes(&params[off..])?.context("capabilities: serial_number")?;
    off += used;
    let (sw, used) = dec_bytes(&params[off..])?.context("capabilities: software_id")?;
    off += used;
    let vals = dec_n_svars(&params[off..], 8)?;
    Ok(CameraCaps {
        camera_id,
        serial_number: Some(String::from_utf8_lossy(sn).into_owned()),
        software_id: Some(String::from_utf8_lossy(sw).into_owned()),
        pan: AxisRange { min: vals[0], max: vals[1] },
        tilt: AxisRange { min: vals[2], max: vals[3] },
        zoom: AxisRange { min: vals[4], max: vals[5] },
        focus: AxisRange { min: vals[6], max: vals[7] },
    })
}

fn parse_caps_compact(params: &[u8]) -> Result<Option<CameraCaps>> {
    let mut vals = [0i64; 9];
    let mut off = 0usize;
    for slot in &mut vals {
        let Some((v, used)) = dec_svar(&params[off..])? else { return Ok(None) };
        *slot = v;
        off += used;
    }
    if off != params.len() {
        return Ok(None);
    }
    if vals[1] >= vals[2] || vals[3] >= vals[4] || vals[5] >= vals[6] || vals[7] >= vals[8] {
        return Ok(None);
    }
    Ok(Some(CameraCaps {
        camera_id: vals[0],
        serial_number: None,
        software_id: None,
        pan: AxisRange { min: vals[1], max: vals[2] },
        tilt: AxisRange { min: vals[3], max: vals[4] },
        zoom: AxisRange { min: vals[5], max: vals[6] },
        focus: AxisRange { min: vals[7], max: vals[8] },
    }))
}

pub fn parse_position(params: &[u8]) -> Result<NativePosition> {
    let v = dec_n_svars(params, 4)?;
    Ok(NativePosition { pan: v[0], tilt: v[1], zoom: v[2], focus: v[3] })
}

pub fn parse_status(params: &[u8]) -> Result<CameraStatus> {
    if params.len() < 5 {
        bail!("DORIC status too short");
    }
    let flipped = params[0] != 0;
    let mirrored = params[1] != 0;
    let (focus_mode, used) = dec_uvar(&params[2..])?.context("status: focus_mode")?;
    let rest = &params[2 + used..];
    if rest.len() < 2 {
        bail!("DORIC status truncated");
    }
    Ok(CameraStatus { flipped, mirrored, focus_mode, powered: rest[0] != 0, upside_down: rest[1] != 0 })
}

pub fn parse_faces(params: &[u8]) -> Result<Vec<FaceDetection>> {
    let (count, mut off) = dec_uvar(params)?.context("faces: count")?;
    if count > 128 {
        bail!("faces count too large: {count}");
    }
    let mut out = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let mut f = [0i64; 5];
        for slot in &mut f {
            let (v, used) = dec_svar(&params[off..])?.context("faces: field")?;
            *slot = v;
            off += used;
        }
        out.push(FaceDetection { x: f[0], y: f[1], size: f[2], confidence: f[3], seq: f[4] });
    }
    Ok(out)
}

pub fn parse_motion_report(params: &[u8]) -> Result<MotionGrid> {
    let (count, off) = dec_uvar(params)?.context("motion: count")?;
    let count = count as usize;
    if count > 4096 || off + count > params.len() {
        bail!("invalid motion grid length {count}");
    }
    let cells: Vec<bool> = params[off..off + count].iter().map(|&b| b != 0).collect();
    Ok(MotionGrid::from_cells(cells))
}

// ------------------------------------------------------------------ TLS config

#[derive(Debug)]
struct AcceptCameraCert(Arc<rustls::crypto::CryptoProvider>);

impl ServerCertVerifier for AcceptCameraCert {
    fn verify_server_cert(
        &self,
        _end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> std::result::Result<ServerCertVerified, rustls::Error> {
        Ok(ServerCertVerified::assertion())
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> std::result::Result<HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls12_signature(message, cert, dss, &self.0.signature_verification_algorithms)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> std::result::Result<HandshakeSignatureValid, rustls::Error> {
        rustls::crypto::verify_tls13_signature(message, cert, dss, &self.0.signature_verification_algorithms)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.0.signature_verification_algorithms.supported_schemes()
    }
}

fn tls_client_config() -> Result<Arc<ClientConfig>> {
    let provider = Arc::new(rustls::crypto::ring::default_provider());
    let cfg = ClientConfig::builder_with_provider(provider.clone())
        .with_protocol_versions(&[&rustls::version::TLS12, &rustls::version::TLS13])
        .context("TLS protocol versions")?
        .dangerous()
        .with_custom_certificate_verifier(Arc::new(AcceptCameraCert(provider)))
        .with_no_client_auth();
    Ok(Arc::new(cfg))
}

/// Parse `name=host[:port]` or `host[:port]` into `(optional_name, target)`.
pub fn parse_named_camera(spec: &str) -> (Option<String>, String) {
    if let Some((name, rest)) = spec.split_once('=')
        && !name.is_empty()
        && !rest.is_empty()
    {
        return (Some(name.trim().to_string()), rest.trim().to_string());
    }
    (None, spec.trim().to_string())
}

pub fn parse_camera_target(s: &str) -> Result<(String, u16)> {
    let s = s.strip_prefix("doric:").unwrap_or(s).trim();
    if s.is_empty() {
        bail!("empty camera address");
    }
    if let Some(bracketed) = s.strip_prefix('[') {
        let (host, after) = bracketed.split_once(']').context("IPv6 address missing ']'")?;
        let port = if let Some(p) = after.strip_prefix(':') {
            p.parse().context("invalid port")?
        } else if after.is_empty() {
            DEFAULT_PORT
        } else {
            bail!("unexpected trailing '{after}'");
        };
        return Ok((host.to_string(), port));
    }
    if let Some((h, p)) = s.rsplit_once(':')
        && !h.contains(':')
    {
        return Ok((h.to_string(), p.parse().context("invalid port")?));
    }
    Ok((s.to_string(), DEFAULT_PORT))
}

// --------------------------------------------------------------- async client

trait DynAsyncWrite: AsyncWrite + Unpin + Send {}
impl<T: AsyncWrite + Unpin + Send> DynAsyncWrite for T {}

/// Shared, thread-safe async handle to a connected Cisco Precision 60 camera.
#[derive(Clone)]
pub struct DoricClient {
    writer: Arc<Mutex<Box<dyn DynAsyncWrite>>>,
    ctrl_svc: u64,
    state: Arc<RwLock<CameraState>>,
    pos_notify: Arc<Notify>,
    status_notify: Arc<Notify>,
    config_notify: Arc<Notify>,
    reader_task: Arc<Mutex<Option<tokio::task::JoinHandle<()>>>>,
}

impl DoricClient {
    /// Connect to a Cisco Precision 60 at `host` or `host:port` (default port 13496).
    pub async fn connect(target: &str) -> Result<Self> {
        let (host, port) = parse_camera_target(target)?;
        let addr_str = if host.contains(':') { format!("[{host}]:{port}") } else { format!("{host}:{port}") };
        let tcp = tokio::time::timeout(Duration::from_secs(5), TcpStream::connect(&addr_str))
            .await
            .with_context(|| format!("timed out connecting to {addr_str}"))?
            .with_context(|| format!("connecting to {addr_str}"))?;
        tcp.set_nodelay(true)?;

        let sni_host = host.split('%').next().unwrap_or(&host);
        let server_name = ServerName::try_from(sni_host.to_string())
            .or_else(|_| ServerName::try_from("doric.local".to_string()))?;
        let connector = TlsConnector::from(tls_client_config()?);
        let tls = tokio::time::timeout(Duration::from_secs(5), connector.connect(server_name, tcp))
            .await
            .with_context(|| format!("TLS handshake timed out with {addr_str}"))?
            .with_context(|| format!("TLS handshake failed with {addr_str}"))?;

        Self::from_io(tls, addr_str).await
    }

    /// Negotiate DORIC dynamically over any `AsyncRead + AsyncWrite` stream.
    pub async fn from_io<S>(mut io: S, target: String) -> Result<Self>
    where
        S: AsyncRead + AsyncWrite + Unpin + Send + 'static,
    {
        let mut sal = [0u8; 7];
        tokio::time::timeout(Duration::from_secs(3), io.read_exact(&mut sal))
            .await
            .context("timed out waiting for camera DORIC salutation")?
            .context("reading camera DORIC salutation")?;
        if &sal != SALUTATION {
            bail!("unexpected DORIC salutation: {:02x?}", sal);
        }
        let intro_len = read_uvar_async(&mut io).await.context("reading intro length")? as usize;
        if intro_len == 0 || intro_len > 65_536 {
            bail!("invalid DORIC intro length {intro_len}");
        }
        let mut intro_body = vec![0u8; intro_len];
        io.read_exact(&mut intro_body).await.context("reading intro body")?;

        let (cam_tx, off) = dec_hash_set(&intro_body).context("camera tx hashes")?;
        let (cam_rx, _) = dec_hash_set(&intro_body[off..]).context("camera rx hashes")?;

        let sw_upd_svc = cam_rx.iter().position(|h| h.as_slice() == SOFTWARE_UPDATER_HASH).map(|i| i as u64);
        let sw_obs_svc = cam_tx.iter().position(|h| h.as_slice() == SOFTWARE_UPDATE_OBSERVER_HASH).map(|i| i as u64);
        let ctrl_svc = cam_rx
            .iter()
            .position(|h| h.as_slice() != SOFTWARE_UPDATER_HASH)
            .context("camera did not advertise HalleyController")? as u64;
        let obs_svc = cam_tx
            .iter()
            .position(|h| h.as_slice() != SOFTWARE_UPDATE_OBSERVER_HASH)
            .context("camera did not advertise HalleyObserver")? as u64;

        let mut reply_body = Vec::with_capacity(intro_len);
        enc_hash_set(&cam_rx, &mut reply_body);
        enc_hash_set(&cam_tx, &mut reply_body);
        let mut banner = Vec::with_capacity(SALUTATION.len() + 4 + reply_body.len());
        banner.extend_from_slice(SALUTATION);
        enc_uvar(reply_body.len() as u64, &mut banner);
        banner.extend_from_slice(&reply_body);
        io.write_all(&banner).await?;
        io.flush().await?;

        let (mut rd, wr): (_, WriteHalf<S>) = tokio::io::split(io);
        let state = Arc::new(RwLock::new(CameraState {
            connected: true,
            target,
            model: None,
            video_format: None,
            caps: CameraCaps::default(),
            position: None,
            status: None,
            config: CameraConfig::default(),
            faces: Vec::new(),
            motion: None,
        }));
        let pos_notify = Arc::new(Notify::new());
        let status_notify = Arc::new(Notify::new());
        let caps_notify = Arc::new(Notify::new());
        let config_notify = Arc::new(Notify::new());

        let r_state = state.clone();
        let r_pos = pos_notify.clone();
        let r_status = status_notify.clone();
        let r_caps = caps_notify.clone();
        let r_cfg = config_notify.clone();
        let handle = tokio::spawn(async move {
            let mut rx = Vec::with_capacity(8192);
            let mut tmp = [0u8; 4096];
            loop {
                match rd.read(&mut tmp).await {
                    Ok(0) => {
                        debug!("DORIC camera closed stream");
                        break;
                    }
                    Ok(n) => rx.extend_from_slice(&tmp[..n]),
                    Err(e) => {
                        debug!("DORIC read error: {e}");
                        break;
                    }
                }
                let mut off = 0usize;
                while off < rx.len() {
                    let Ok(Some((flen, hdr))) = dec_uvar(&rx[off..]) else { break };
                    let flen = flen as usize;
                    if flen > MAX_FRAME_LEN {
                        warn!("DORIC frame size {flen} exceeds limit");
                        off = rx.len();
                        break;
                    }
                    if off + hdr + flen > rx.len() {
                        break;
                    }
                    let body = &rx[off + hdr..off + hdr + flen];
                    off += hdr + flen;
                    if let Err(e) = handle_callback(body, obs_svc, sw_obs_svc, &r_state, &r_pos, &r_status, &r_caps, &r_cfg).await {
                        debug!("callback parse error: {e}");
                    }
                }
                if off > 0 {
                    rx.drain(..off);
                }
            }
            r_state.write().await.connected = false;
            r_pos.notify_waiters();
            r_status.notify_waiters();
            r_caps.notify_waiters();
            r_cfg.notify_waiters();
        });

        let client = Self {
            writer: Arc::new(Mutex::new(Box::new(wr))),
            ctrl_svc,
            state,
            pos_notify,
            status_notify,
            config_notify,
            reader_task: Arc::new(Mutex::new(Some(handle))),
        };

        let mut sub_param = Vec::with_capacity(2);
        enc_uvar(OBSERVER_OBJECT_ID, &mut sub_param);
        if let Some(sw) = sw_upd_svc {
            client.send_svc(sw, method::SUBSCRIBE, &sub_param).await?;
        }
        client.send_ctrl(method::SUBSCRIBE, &sub_param).await?;
        client.send_ctrl(method::GET_CAPABILITIES, &[]).await?;
        client.send_ctrl(method::GET_STATUS, &[]).await?;
        client.send_ctrl(method::GET_POSITION, &[]).await?;

        let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
        let mut got_caps = false;
        loop {
            {
                let st = client.state.read().await;
                if !st.connected {
                    bail!("camera disconnected during startup");
                }
                if got_caps && st.position.is_some() && st.status.is_some() {
                    break;
                }
            }
            if tokio::time::Instant::now() >= deadline {
                break;
            }
            tokio::select! {
                _ = caps_notify.notified() => { got_caps = true; }
                _ = client.pos_notify.notified() => {}
                _ = tokio::time::sleep(Duration::from_millis(150)) => {}
            }
        }
        if client.state.read().await.position.is_none() {
            bail!("camera did not answer initial position query");
        }
        Ok(client)
    }

    async fn send_svc(&self, svc: u64, method_id: u64, params: &[u8]) -> Result<()> {
        let pkt = encode_invocation(svc, OBJECT_ID, method_id, params);
        let mut w = self.writer.lock().await;
        w.write_all(&pkt).await?;
        w.flush().await?;
        Ok(())
    }

    pub async fn send_ctrl(&self, method_id: u64, params: &[u8]) -> Result<()> {
        self.send_svc(self.ctrl_svc, method_id, params).await
    }

    pub async fn state(&self) -> CameraState {
        self.state.read().await.clone()
    }

    pub async fn refresh_position(&self) -> Result<NativePosition> {
        let notified = self.pos_notify.notified();
        self.send_ctrl(method::GET_POSITION, &[]).await?;
        let _ = tokio::time::timeout(Duration::from_millis(800), notified).await;
        self.state.read().await.position.context("no position reported yet")
    }

    pub async fn refresh_status(&self) -> Result<CameraStatus> {
        let notified = self.status_notify.notified();
        self.send_ctrl(method::GET_STATUS, &[]).await?;
        let _ = tokio::time::timeout(Duration::from_millis(800), notified).await;
        self.state.read().await.status.context("no status reported yet")
    }

    /// Apply a full `CameraConfig` via `HalleyController.configure` (`0x12`).
    pub async fn configure(&self, cfg: CameraConfig) -> Result<()> {
        let notified = self.config_notify.notified();
        self.send_ctrl(method::CONFIGURE, &cfg.encode()).await?;
        self.state.write().await.config = cfg;
        let _ = tokio::time::timeout(Duration::from_millis(800), notified).await;
        Ok(())
    }

    /// Mutate the cached `CameraConfig` and push the updated configuration to the camera.
    pub async fn update_config<F: FnOnce(&mut CameraConfig)>(&self, f: F) -> Result<CameraConfig> {
        let mut cfg = self.state.read().await.config;
        f(&mut cfg);
        self.configure(cfg).await?;
        Ok(cfg)
    }

    /// Set absolute native motor coordinates (any `None` axis is untouched).
    pub async fn set_ptzf(&self, pan: Option<i64>, tilt: Option<i64>, zoom: Option<i64>, focus: Option<i64>) -> Result<()> {
        let caps = self.state.read().await.caps.clone();
        let params = encode_ptzf(
            pan.map(|v| caps.pan.clamp(v)),
            tilt.map(|v| caps.tilt.clamp(v)),
            zoom.map(|v| caps.zoom.clamp(v)),
            focus.map(|v| caps.focus.clamp(v)),
        );
        self.send_ctrl(method::SET_PTZF, &params).await
    }

    /// Combined optical + 2x digital pan/tilt/zoom (`pan_tilt_optical_digital`, `0x02`).
    pub async fn set_pt_optical_digital(&self, pan: f32, tilt: f32, optical_zoom: f32, digital_zoom: f32) -> Result<()> {
        let mut params = Vec::with_capacity(16);
        for v in [pan, tilt, optical_zoom, digital_zoom] {
            params.extend_from_slice(&v.to_be_bytes());
        }
        self.send_ctrl(method::PAN_TILT_OPTICAL_DIGITAL, &params).await
    }

    /// Move to normalised coordinates: pan (-1=left..+1=right), tilt (-1=down..+1=up), zoom (0=wide..1=tele).
    pub async fn goto_norm(&self, pan: Option<f64>, tilt: Option<f64>, zoom: Option<f64>) -> Result<()> {
        let caps = self.state.read().await.caps.clone();
        let np = pan.map(|p| caps.pan.dev_of_norm(-p));
        let nt = tilt.map(|t| caps.tilt.dev_of_norm(t));
        let nz = zoom.map(|z| caps.zoom.dev_of_unit(z));
        self.set_ptzf(np, nt, nz, None).await
    }

    /// Continuous pan/tilt drive. `pan_dir`: -1=left, 0=stop, +1=right; `tilt_dir`: -1=down, 0=stop, +1=up.
    pub async fn drive_pt(&self, pan_dir: i8, tilt_dir: i8, pan_speed: i64, tilt_speed: i64) -> Result<()> {
        let ps = pan_speed.clamp(1, 15);
        let ts = tilt_speed.clamp(1, 15);
        let mut params = Vec::with_capacity(8);
        let mid = match (pan_dir.signum(), tilt_dir.signum()) {
            (0, 0) => method::RAMP_PT_STOP,
            (-1, 0) => {
                enc_svar(ps, &mut params);
                method::RAMP_LEFT
            }
            (1, 0) => {
                enc_svar(ps, &mut params);
                method::RAMP_RIGHT
            }
            (0, 1) => {
                enc_svar(ts, &mut params);
                method::RAMP_UP
            }
            (0, -1) => {
                enc_svar(ts, &mut params);
                method::RAMP_DOWN
            }
            (-1, 1) => {
                enc_svar(ps, &mut params);
                enc_svar(ts, &mut params);
                method::RAMP_UP_LEFT
            }
            (1, 1) => {
                enc_svar(ps, &mut params);
                enc_svar(ts, &mut params);
                method::RAMP_UP_RIGHT
            }
            (-1, -1) => {
                enc_svar(ps, &mut params);
                enc_svar(ts, &mut params);
                method::RAMP_DOWN_LEFT
            }
            (1, -1) => {
                enc_svar(ps, &mut params);
                enc_svar(ts, &mut params);
                method::RAMP_DOWN_RIGHT
            }
            _ => method::RAMP_PT_STOP,
        };
        self.send_ctrl(mid, &params).await
    }

    /// Continuous zoom drive: +1 = tele/in, -1 = wide/out, 0 = stop; speed 1..=15.
    pub async fn drive_zoom(&self, dir: i8, speed: i64) -> Result<()> {
        let sp = speed.clamp(1, 15);
        let mut params = Vec::with_capacity(4);
        let mid = match dir.signum() {
            1 => {
                enc_svar(sp, &mut params);
                method::RAMP_ZOOM_IN
            }
            -1 => {
                enc_svar(sp, &mut params);
                method::RAMP_ZOOM_OUT
            }
            _ => method::RAMP_ZOOM_STOP,
        };
        self.send_ctrl(mid, &params).await
    }

    /// Continuous focus drive: +1 = far, -1 = near, 0 = stop; speed 1..=15.
    pub async fn drive_focus(&self, dir: i8, speed: i64) -> Result<()> {
        let sp = speed.clamp(1, 15);
        let mut params = Vec::with_capacity(4);
        let mid = match dir.signum() {
            1 => {
                enc_svar(sp, &mut params);
                method::FOCUS_FAR
            }
            -1 => {
                enc_svar(sp, &mut params);
                method::FOCUS_NEAR
            }
            _ => method::FOCUS_STOP,
        };
        self.send_ctrl(mid, &params).await
    }

    pub async fn focus_auto(&self) -> Result<()> {
        self.send_ctrl(method::FOCUS_TRIGGER_AUTO, &[]).await
    }

    pub async fn set_focus_distance(&self, distance_m: f32) -> Result<()> {
        self.send_ctrl(method::SET_FOCUS_DISTANCE, &distance_m.to_be_bytes()).await
    }

    pub async fn stop_all(&self) -> Result<()> {
        let _ = self.send_ctrl(method::RAMP_PT_STOP, &[]).await;
        let _ = self.send_ctrl(method::RAMP_ZOOM_STOP, &[]).await;
        let _ = self.send_ctrl(method::FOCUS_STOP, &[]).await;
        Ok(())
    }

    pub async fn home(&self, reset_zoom: bool) -> Result<()> {
        let z = if reset_zoom { Some(self.state.read().await.caps.zoom.min) } else { None };
        self.set_ptzf(Some(0), Some(0), z, None).await
    }

    pub async fn osd_show_text(&self, text: &str, x: i64, y: i64, width: i64, height: i64) -> Result<()> {
        let mut params = Vec::with_capacity(text.len() + 16);
        enc_bytes(text.as_bytes(), &mut params);
        enc_svar(x, &mut params);
        enc_svar(y, &mut params);
        enc_svar(width, &mut params);
        enc_svar(height, &mut params);
        self.send_ctrl(method::OSD_SHOW_TEXT, &params).await
    }

    pub async fn osd_draw_square(&self, x: i64, y: i64, width: i64, height: i64, filled: bool) -> Result<()> {
        let mut params = Vec::with_capacity(16);
        enc_svar(x, &mut params);
        enc_svar(y, &mut params);
        enc_svar(width, &mut params);
        enc_svar(height, &mut params);
        params.push(u8::from(filled));
        self.send_ctrl(method::OSD_DRAW_SQUARE, &params).await
    }

    pub async fn osd_clear(&self) -> Result<()> {
        self.send_ctrl(method::OSD_CLEAR, &[]).await
    }

    pub async fn set_hunter_mode(&self, enabled: bool) -> Result<()> {
        self.send_ctrl(if enabled { method::ENABLE_HUNTER_MODE } else { method::DISABLE_HUNTER_MODE }, &[]).await
    }

    pub async fn hunter_crop(&self, x: i64, y: i64, width: i64, height: i64) -> Result<()> {
        let mut params = Vec::with_capacity(16);
        enc_svar(x, &mut params);
        enc_svar(y, &mut params);
        enc_svar(width, &mut params);
        enc_svar(height, &mut params);
        self.send_ctrl(method::HUNTER_CROP, &params).await
    }

    pub async fn set_speakertrack(&self, enabled: bool) -> Result<()> {
        self.send_ctrl(if enabled { method::ENABLE_SPEAKERTRACK } else { method::DISABLE_SPEAKERTRACK }, &[]).await
    }

    pub async fn start_face_detection(&self) -> Result<()> {
        self.send_ctrl(method::START_FACE_DETECTION, &[]).await
    }

    pub async fn set_system_led(&self, mode: i64) -> Result<()> {
        let mut params = Vec::with_capacity(4);
        enc_svar(mode, &mut params);
        self.send_ctrl(method::SET_SYSTEM_LED, &params).await
    }

    pub async fn set_call_led(&self, led: CallLed) -> Result<()> {
        let mut params = Vec::with_capacity(2);
        enc_uvar(led as u64, &mut params);
        self.send_ctrl(method::SET_CALL_LED, &params).await
    }

    pub async fn power(&self, on: bool) -> Result<()> {
        self.send_ctrl(if on { method::POWER_ON } else { method::POWER_OFF }, &[]).await
    }

    pub async fn reboot(&self) -> Result<()> {
        self.send_ctrl(method::REBOOT, &[]).await
    }

    /// Gracefully shut down the TLS connection so the camera keeps port 13496 healthy.
    pub async fn close(&self) {
        let _ = self.writer.lock().await.shutdown().await;
        if let Some(h) = self.reader_task.lock().await.take() {
            h.abort();
        }
    }
}

// ----------------------------------------------------------------- CameraPool

/// Named camera entry in a multi-camera pool (VISCA addresses 1..=7).
#[derive(Clone)]
pub struct NamedCamera {
    pub id: u8,
    pub name: String,
    pub client: DoricClient,
}

#[derive(Clone)]
pub struct CameraPool {
    cameras: Arc<Vec<NamedCamera>>,
}

impl CameraPool {
    #[cfg(test)]
    pub fn from_cameras(cameras: Vec<NamedCamera>) -> Result<Self> {
        if cameras.is_empty() {
            bail!("at least one camera must be configured");
        }
        Ok(Self { cameras: Arc::new(cameras) })
    }

    /// Connect to one or more cameras given as `host[:port]` or `name=host[:port]`.
    pub async fn connect_all(specs: &[String]) -> Result<Self> {
        if specs.is_empty() {
            bail!("at least one camera address is required");
        }
        let mut cameras = Vec::with_capacity(specs.len());
        for (idx, spec) in specs.iter().enumerate() {
            let (opt_name, target) = parse_named_camera(spec);
            let id = (idx + 1) as u8;
            let name = opt_name.unwrap_or_else(|| format!("cam{id}"));
            let client = DoricClient::connect(&target)
                .await
                .with_context(|| format!("connecting to camera '{name}' ({target})"))?;
            cameras.push(NamedCamera { id, name, client });
        }
        Ok(Self { cameras: Arc::new(cameras) })
    }

    pub fn list(&self) -> &[NamedCamera] {
        &self.cameras
    }

    pub fn by_id(&self, id: u8) -> Option<&NamedCamera> {
        self.cameras.iter().find(|c| c.id == id)
    }

    /// Resolve a camera by name, numeric ID (`"1"`), or default to camera 1 if `None`.
    pub fn resolve(&self, selector: Option<&str>) -> Result<&NamedCamera> {
        let Some(sel) = selector.map(str::trim).filter(|s| !s.is_empty()) else {
            return self.cameras.first().context("no cameras connected");
        };
        if let Ok(id) = sel.parse::<u8>()
            && let Some(cam) = self.by_id(id)
        {
            return Ok(cam);
        }
        if let Some(cam) = self.cameras.iter().find(|c| c.name.eq_ignore_ascii_case(sel)) {
            return Ok(cam);
        }
        let names: Vec<String> = self.cameras.iter().map(|c| format!("{} ({})", c.id, c.name)).collect();
        bail!("unknown camera '{sel}'; available: {}", names.join(", "))
    }

    pub async fn stop_all(&self) {
        for cam in self.cameras.iter() {
            let _ = cam.client.stop_all().await;
        }
    }

    pub async fn close_all(&self) {
        for cam in self.cameras.iter() {
            cam.client.close().await;
        }
    }
}

async fn read_uvar_async<R: AsyncRead + Unpin>(r: &mut R) -> Result<u64> {
    let mut v = 0u64;
    for _ in 0..10 {
        let b = r.read_u8().await?;
        v = (v << 7) | u64::from(b & 0x7F);
        if b & 0x80 == 0 {
            return Ok(v);
        }
    }
    bail!("DORIC uvarint exceeds 10 bytes")
}

#[allow(clippy::too_many_arguments)]
async fn handle_callback(
    body: &[u8],
    obs_svc: u64,
    sw_obs_svc: Option<u64>,
    state: &Arc<RwLock<CameraState>>,
    pos_notify: &Arc<Notify>,
    status_notify: &Arc<Notify>,
    caps_notify: &Arc<Notify>,
    config_notify: &Arc<Notify>,
) -> Result<()> {
    let mut bo = 0usize;
    let Some((svc, u)) = dec_uvar(&body[bo..])? else { return Ok(()) };
    bo += u;
    let Some((_oid, u)) = dec_uvar(&body[bo..])? else { return Ok(()) };
    bo += u;
    let Some((mid, u)) = dec_uvar(&body[bo..])? else { return Ok(()) };
    bo += u;
    let params = &body[bo..];

    if sw_obs_svc == Some(svc) && mid == 1 {
        if let Ok(Some((s, _))) = dec_bytes(params) {
            state.write().await.model = Some(String::from_utf8_lossy(s).into_owned());
        }
        return Ok(());
    }
    if svc != obs_svc {
        return Ok(());
    }
    match mid {
        obs::ON_FACES => {
            if let Ok(faces) = parse_faces(params) {
                state.write().await.faces = faces;
            }
        }
        obs::ON_MOTION_REPORT => {
            if let Ok(grid) = parse_motion_report(params) {
                state.write().await.motion = Some(grid);
            }
        }
        obs::ON_CONFIG_COMPLETE => {
            config_notify.notify_waiters();
        }
        obs::ON_CAPABILITIES => {
            if let Ok(c) = parse_capabilities(params) {
                state.write().await.caps = c;
                caps_notify.notify_waiters();
            }
        }
        obs::ON_STATUS => {
            if let Ok(s) = parse_status(params) {
                state.write().await.status = Some(s);
                status_notify.notify_waiters();
            }
        }
        obs::ON_POSITION => {
            if let Ok(p) = parse_position(params) {
                state.write().await.position = Some(p);
                pos_notify.notify_waiters();
            }
        }
        obs::ON_VIDEO_FORMAT => {
            if let Ok(Some((vf, _))) = dec_svar(params) {
                let mut st = state.write().await;
                st.video_format = Some(vf);
                st.config.video_format = vf;
            }
        }
        _ => {}
    }
    Ok(())
}

// --------------------------------------------------------------- NOD discovery

#[derive(Debug, Clone, Serialize)]
pub struct DiscoveredCamera {
    pub address: String,
    pub node_name: String,
    pub device_type: u32,
}

/// Probe IPv6 link-local multicast (`ff02::1:13491`) using Cisco's NOD protocol.
pub async fn discover_nod(timeout: Duration) -> Result<Vec<DiscoveredCamera>> {
    let sock = UdpSocket::bind("[::]:0").await.context("binding IPv6 UDP socket")?;
    let dest: SocketAddr = format!("[ff02::1]:{NOD_PORT}").parse()?;
    let _ = sock.send_to(b"NOD\x01", dest).await;

    let mut found = Vec::new();
    let deadline = tokio::time::Instant::now() + timeout;
    let mut buf = [0u8; 4096];
    loop {
        let left = deadline.saturating_duration_since(tokio::time::Instant::now());
        if left.is_zero() {
            break;
        }
        match tokio::time::timeout(left, sock.recv_from(&mut buf)).await {
            Ok(Ok((n, src))) => {
                if let Some((name, dev_type)) = decode_nod_indication(&buf[..n]) {
                    let addr = src.ip().to_string();
                    if !found.iter().any(|d: &DiscoveredCamera| d.address == addr) {
                        found.push(DiscoveredCamera { address: addr, node_name: name, device_type: dev_type });
                    }
                }
            }
            _ => break,
        }
    }
    Ok(found)
}

pub fn decode_nod_indication(data: &[u8]) -> Option<(String, u32)> {
    if data.len() < 4 || &data[..3] != b"NOD" || data[3] != 0x02 {
        return None;
    }
    let mut off = 4usize;
    let mut name = None;
    let mut dev_type = None;
    while off + 4 <= data.len() {
        let attr = u16::from_be_bytes([data[off], data[off + 1]]);
        let len = u16::from_be_bytes([data[off + 2], data[off + 3]]) as usize;
        off += 4;
        if off + len > data.len() {
            return None;
        }
        let val = &data[off..off + len];
        match attr {
            0x0010 => {
                let trimmed = val.split(|&b| b == 0).next().unwrap_or(val);
                name = Some(String::from_utf8_lossy(trimmed).into_owned());
            }
            0x0011 if len == 4 => {
                dev_type = Some(u32::from_be_bytes([val[0], val[1], val[2], val[3]]));
            }
            _ => {}
        }
        let pad = (4 - (len % 4)) % 4;
        off += len + pad;
    }
    Some((name?, dev_type?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn varint_roundtrip() {
        for v in [0u64, 1, 127, 128, 134, 16_383, 65_543] {
            let mut b = Vec::new();
            enc_uvar(v, &mut b);
            assert_eq!(dec_uvar(&b).unwrap(), Some((v, b.len())));
        }
        for v in [0i64, 1, -1, 63, -63, 64, -64, 128, -128, 1000, -500, 5000, -3600, 14864, 42_595_529] {
            let mut b = Vec::new();
            enc_svar(v, &mut b);
            assert_eq!(dec_svar(&b).unwrap(), Some((v, b.len())));
        }
    }

    #[test]
    fn capabilities_compact_and_extended() {
        let compact = [
            0x80, 0x55, 0xdc, 0x10, 0x9c, 0x10, 0xc5, 0x0a, 0x85, 0x0a, 0xa0, 0x20, 0x80, 0xf4, 0x10, 0xa0, 0x00, 0xa6, 0x1a,
        ];
        let c = parse_capabilities(&compact).unwrap();
        assert_eq!((c.pan.min, c.pan.max), (-3600, 3600));
        assert_eq!((c.tilt.min, c.tilt.max), (-650, 650));
        assert_eq!((c.zoom.min, c.zoom.max), (4128, 14864));
        assert_eq!((c.focus.min, c.focus.max), (4096, 4890));
    }

    #[test]
    fn config_encoding_matches_capture() {
        let bytes = CameraConfig::default().encode();
        assert_eq!(bytes, vec![1, 0, 1, 0, 1, 0, 0, 2, 2, 1, 0, 1, 2, 3, 0]);
    }

    #[test]
    fn parse_real_face_and_motion_packets() {
        // Real on_faces payload: 1 face at (946, 676), size=41, conf=6, seq=2479.
        let face_pkt = [0x01, 0x87, 0x32, 0x85, 0x24, 0x29, 0x06, 0x93, 0x2f];
        let faces = parse_faces(&face_pkt).unwrap();
        assert_eq!(faces.len(), 1);
        assert_eq!(faces[0], FaceDetection { x: 946, y: 676, size: 41, confidence: 6, seq: 2479 });

        let mut motion = vec![0x83, 0x24]; // 420 cells
        motion.extend(std::iter::repeat_n(0u8, 420));
        motion[2 + 14 + 7 * 28] = 1; // center-ish cell
        let g = parse_motion_report(&motion).unwrap();
        assert_eq!((g.cols, g.rows, g.active_cells), (28, 15, 1));
        let (cx, cy) = g.centroid().unwrap();
        assert!((cx - 0.5).abs() < 0.05 && (cy - 0.5).abs() < 0.05);
    }

    #[test]
    fn nod_indication_decode() {
        let mut pkt = b"NOD\x02".to_vec();
        pkt.extend_from_slice(&0x0010u16.to_be_bytes());
        pkt.extend_from_slice(&5u16.to_be_bytes());
        pkt.extend_from_slice(b"hal01\0\0\0");
        pkt.extend_from_slice(&0x0011u16.to_be_bytes());
        pkt.extend_from_slice(&4u16.to_be_bytes());
        pkt.extend_from_slice(&2u32.to_be_bytes());
        assert_eq!(decode_nod_indication(&pkt), Some(("hal01".into(), 2)));
    }
}
