//! Built-in Model Context Protocol (MCP) JSON-RPC 2.0 server over stdio.
//!
//! Run `cisco-p60-bridge mcp <camera>...` to expose full multi-camera PTZ,
//! image/ISP configuration, OSD drawing, digital crop, face detection, motion
//! grid telemetry, presets, and power controls directly to MCP clients.

use std::sync::Arc;
use std::time::Duration;

use anyhow::{Result, bail};
use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::Mutex;

use crate::doric::{CallLed, CameraPool};
use crate::visca::PresetStore;

const PROTOCOL_VERSION: &str = "2024-11-05";

pub async fn serve_stdio(pool: CameraPool, presets: Arc<Mutex<PresetStore>>) -> Result<()> {
    let stdin = tokio::io::stdin();
    let mut stdout = tokio::io::stdout();
    let mut lines = BufReader::new(stdin).lines();

    while let Some(line) = lines.next_line().await? {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let req: Value = match serde_json::from_str(trimmed) {
            Ok(v) => v,
            Err(e) => {
                let err = json!({
                    "jsonrpc": "2.0",
                    "id": Value::Null,
                    "error": { "code": -32700, "message": format!("parse error: {e}") }
                });
                write_json(&mut stdout, &err).await?;
                continue;
            }
        };
        if let Some(resp) = handle_rpc(&pool, &presets, &req).await {
            write_json(&mut stdout, &resp).await?;
        }
    }
    Ok(())
}

async fn write_json<W: AsyncWriteExt + Unpin>(out: &mut W, v: &Value) -> Result<()> {
    let mut line = serde_json::to_string(v)?;
    line.push('\n');
    out.write_all(line.as_bytes()).await?;
    out.flush().await?;
    Ok(())
}

pub async fn handle_rpc(pool: &CameraPool, presets: &Arc<Mutex<PresetStore>>, req: &Value) -> Option<Value> {
    let id = req.get("id").cloned();
    let method = req.get("method").and_then(Value::as_str).unwrap_or("");
    let params = req.get("params").cloned().unwrap_or_else(|| json!({}));

    // Notifications (no id) require no response.
    if id.is_none() || method.starts_with("notifications/") {
        return None;
    }
    let id = id.unwrap();

    let result = match method {
        "initialize" => Ok(json!({
            "protocolVersion": PROTOCOL_VERSION,
            "capabilities": {
                "tools": { "listChanged": false }
            },
            "serverInfo": {
                "name": "cisco-p60-bridge",
                "version": env!("CARGO_PKG_VERSION")
            }
        })),
        "ping" => Ok(json!({})),
        "tools/list" => Ok(json!({ "tools": tool_definitions() })),
        "tools/call" => {
            let name = params.get("name").and_then(Value::as_str).unwrap_or("");
            let args = params.get("arguments").cloned().unwrap_or_else(|| json!({}));
            match call_tool(pool, presets, name, &args).await {
                Ok(data) => Ok(json!({
                    "content": [{ "type": "text", "text": serde_json::to_string_pretty(&data).unwrap_or_default() }],
                    "isError": false
                })),
                Err(e) => Ok(json!({
                    "content": [{ "type": "text", "text": format!("Error: {e:#}") }],
                    "isError": true
                })),
            }
        }
        other => Err((-32601, format!("method not found: {other}"))),
    };

    Some(match result {
        Ok(res) => json!({ "jsonrpc": "2.0", "id": id, "result": res }),
        Err((code, msg)) => json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": msg } }),
    })
}

fn tool_definitions() -> Value {
    let cam_prop = json!({
        "type": "string",
        "description": "Camera name or 1-based ID (defaults to camera 1)"
    });
    json!([
        {
            "name": "list_cameras",
            "description": "List all connected Cisco Precision 60 cameras, their IDs, names, models, and current positions.",
            "inputSchema": { "type": "object", "properties": {} }
        },
        {
            "name": "get_status",
            "description": "Query a camera's live position (normalised and native motor coordinates), capabilities, power/status, ISP config, detected faces, and motion summary.",
            "inputSchema": { "type": "object", "properties": { "camera": cam_prop } }
        },
        {
            "name": "move_absolute",
            "description": "Move a camera to an absolute position. Use normalised pan (-1 left..+1 right), tilt (-1 down..+1 up), zoom (0 wide..1 tele), or raw native motor coordinates.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "pan": { "type": "number", "minimum": -1.0, "maximum": 1.0 },
                    "tilt": { "type": "number", "minimum": -1.0, "maximum": 1.0 },
                    "zoom": { "type": "number", "minimum": 0.0, "maximum": 1.0 },
                    "raw_pan": { "type": "integer" },
                    "raw_tilt": { "type": "integer" },
                    "raw_zoom": { "type": "integer" },
                    "raw_focus": { "type": "integer" },
                    "wait_seconds": { "type": "number", "default": 0.5 }
                }
            }
        },
        {
            "name": "drive",
            "description": "Continuously drive pan/tilt/zoom for a short duration, then automatically stop.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "pan": { "type": "integer", "enum": [-1, 0, 1], "description": "-1=left, 0=stop, 1=right" },
                    "tilt": { "type": "integer", "enum": [-1, 0, 1], "description": "-1=down, 0=stop, 1=up" },
                    "zoom": { "type": "integer", "enum": [-1, 0, 1], "description": "-1=out, 0=stop, 1=in" },
                    "speed": { "type": "integer", "minimum": 1, "maximum": 15, "default": 5 },
                    "seconds": { "type": "number", "minimum": 0.05, "maximum": 10.0, "default": 0.5 }
                }
            }
        },
        {
            "name": "home",
            "description": "Center pan and tilt (optionally also reset zoom to wide angle).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "zoom_wide": { "type": "boolean", "default": false }
                }
            }
        },
        {
            "name": "stop",
            "description": "Immediately stop all pan, tilt, zoom, and focus motion on a camera (or all cameras if camera is omitted and all=true).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "all": { "type": "boolean", "default": false }
                }
            }
        },
        {
            "name": "focus",
            "description": "Trigger autofocus, set manual focus (0..1), or set focus distance in meters.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "auto": { "type": "boolean" },
                    "value": { "type": "number", "minimum": 0.0, "maximum": 1.0 },
                    "distance_m": { "type": "number", "minimum": 0.1 }
                }
            }
        },
        {
            "name": "preset",
            "description": "Save, recall, remove, or list camera position presets (0..255).",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "camera": cam_prop,
                    "action": { "type": "string", "enum": ["save", "recall", "remove", "list"] },
                    "slot": { "type": "integer", "minimum": 0, "maximum": 255 }
                }
            }
        },
        {
            "name": "configure_image",
            "description": "Configure camera ISP and HDMI/SDI output settings (flip, mirror, backlight, brightness, white balance, exposure compensation, gamma, IR mode, power-line frequency, video format).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "flip_mode": { "type": "string", "enum": ["on", "off", "auto"] },
                    "mirror_mode": { "type": "string", "enum": ["on", "off", "auto"] },
                    "backlight_on": { "type": "boolean" },
                    "brightness_auto": { "type": "boolean" },
                    "brightness_level": { "type": "integer" },
                    "whitebalance_auto": { "type": "boolean" },
                    "whitebalance_level": { "type": "integer" },
                    "exposure_compensation_level": { "type": "integer" },
                    "gamma_auto": { "type": "boolean" },
                    "gamma_level": { "type": "integer" },
                    "ir_mode_on": { "type": "boolean" },
                    "power_line_frequency": { "type": "string", "enum": ["50hz", "60hz", "auto"] },
                    "video_format": { "type": "integer", "enum": [1, 3], "description": "1=1080p30, 3=1080p60" }
                }
            }
        },
        {
            "name": "osd",
            "description": "Draw text or a rectangle on the camera's HDMI/SDI hardware OSD (1920x1080 canvas), or clear the OSD.",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "camera": cam_prop,
                    "action": { "type": "string", "enum": ["text", "square", "clear"] },
                    "text": { "type": "string" },
                    "x": { "type": "integer", "default": 100 },
                    "y": { "type": "integer", "default": 100 },
                    "width": { "type": "integer", "default": 400 },
                    "height": { "type": "integer", "default": 80 },
                    "filled": { "type": "boolean", "default": false }
                }
            }
        },
        {
            "name": "crop",
            "description": "Control digital crop (hunter mode), speakertrack mode, or combined optical+digital PTZ on the HDMI/SDI output.",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "camera": cam_prop,
                    "action": { "type": "string", "enum": ["enable", "disable", "set", "optical_digital", "speakertrack_on", "speakertrack_off"] },
                    "x": { "type": "integer" },
                    "y": { "type": "integer" },
                    "width": { "type": "integer" },
                    "height": { "type": "integer" },
                    "pan": { "type": "number" },
                    "tilt": { "type": "number" },
                    "optical_zoom": { "type": "number" },
                    "digital_zoom": { "type": "number" }
                }
            }
        },
        {
            "name": "detect_faces",
            "description": "Enable on-camera face detection and return currently detected face boxes (1920x1080 canvas).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "wait_seconds": { "type": "number", "default": 1.0 }
                }
            }
        },
        {
            "name": "get_motion",
            "description": "Return the camera's live 28x15 motion grid summary, centroid, and optional ASCII visualization.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "include_ascii": { "type": "boolean", "default": true }
                }
            }
        },
        {
            "name": "led",
            "description": "Control the camera's front call LED (on, off, blink) or system LED.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "camera": cam_prop,
                    "call_led": { "type": "string", "enum": ["on", "off", "blink"] },
                    "system_led": { "type": "integer" }
                }
            }
        },
        {
            "name": "power",
            "description": "Turn camera power on or into standby.",
            "inputSchema": {
                "type": "object",
                "required": ["on"],
                "properties": {
                    "camera": cam_prop,
                    "on": { "type": "boolean" }
                }
            }
        },
        {
            "name": "reboot",
            "description": "Remotely reboot a camera over DORIC.",
            "inputSchema": { "type": "object", "properties": { "camera": cam_prop } }
        }
    ])
}

async fn call_tool(pool: &CameraPool, presets: &Arc<Mutex<PresetStore>>, name: &str, args: &Value) -> Result<Value> {
    let cam_sel = args.get("camera").and_then(Value::as_str);

    match name {
        "list_cameras" => {
            let mut items = Vec::new();
            for c in pool.list() {
                let st = c.client.state().await;
                items.push(json!({
                    "id": c.id,
                    "name": c.name,
                    "target": st.target,
                    "connected": st.connected,
                    "model": st.model.as_deref().or(st.caps.software_id.as_deref()),
                    "norm_position": st.norm_position(),
                    "native_position": st.position,
                }));
            }
            Ok(json!({ "cameras": items }))
        }

        "get_status" => {
            let cam = pool.resolve(cam_sel)?;
            let _ = cam.client.refresh_position().await;
            let _ = cam.client.refresh_status().await;
            let st = cam.client.state().await;
            let motion_summary = st.motion.as_ref().map(|m| {
                json!({
                    "cols": m.cols,
                    "rows": m.rows,
                    "active_cells": m.active_cells,
                    "centroid": m.centroid(),
                })
            });
            Ok(json!({
                "id": cam.id,
                "name": cam.name,
                "connected": st.connected,
                "target": st.target,
                "model": st.model,
                "video_format": st.video_format,
                "caps": st.caps,
                "norm_position": st.norm_position(),
                "native_position": st.position,
                "status": st.status,
                "config": st.config,
                "faces": st.faces,
                "motion": motion_summary,
            }))
        }

        "move_absolute" => {
            let cam = pool.resolve(cam_sel)?;
            let rp = args.get("raw_pan").and_then(Value::as_i64);
            let rt = args.get("raw_tilt").and_then(Value::as_i64);
            let rz = args.get("raw_zoom").and_then(Value::as_i64);
            let rf = args.get("raw_focus").and_then(Value::as_i64);
            if rp.is_some() || rt.is_some() || rz.is_some() || rf.is_some() {
                cam.client.set_ptzf(rp, rt, rz, rf).await?;
            } else {
                let p = args.get("pan").and_then(Value::as_f64);
                let t = args.get("tilt").and_then(Value::as_f64);
                let z = args.get("zoom").and_then(Value::as_f64);
                cam.client.goto_norm(p, t, z).await?;
            }
            let wait = args.get("wait_seconds").and_then(Value::as_f64).unwrap_or(0.5).clamp(0.0, 5.0);
            if wait > 0.0 {
                tokio::time::sleep(Duration::from_secs_f64(wait)).await;
            }
            let pos = cam.client.refresh_position().await.ok();
            Ok(json!({ "camera": cam.name, "position": pos }))
        }

        "drive" => {
            let cam = pool.resolve(cam_sel)?;
            let pan = args.get("pan").and_then(Value::as_i64).unwrap_or(0) as i8;
            let tilt = args.get("tilt").and_then(Value::as_i64).unwrap_or(0) as i8;
            let zoom = args.get("zoom").and_then(Value::as_i64).unwrap_or(0) as i8;
            let speed = args.get("speed").and_then(Value::as_i64).unwrap_or(5).clamp(1, 15);
            let secs = args.get("seconds").and_then(Value::as_f64).unwrap_or(0.5).clamp(0.05, 10.0);
            if pan != 0 || tilt != 0 {
                cam.client.drive_pt(pan, tilt, speed, speed).await?;
            }
            if zoom != 0 {
                cam.client.drive_zoom(zoom, speed).await?;
            }
            tokio::time::sleep(Duration::from_secs_f64(secs)).await;
            cam.client.stop_all().await?;
            let pos = cam.client.refresh_position().await.ok();
            Ok(json!({ "camera": cam.name, "position": pos }))
        }

        "home" => {
            let cam = pool.resolve(cam_sel)?;
            let zoom_wide = args.get("zoom_wide").and_then(Value::as_bool).unwrap_or(false);
            cam.client.home(zoom_wide).await?;
            Ok(json!({ "camera": cam.name, "ok": true }))
        }

        "stop" => {
            if args.get("all").and_then(Value::as_bool).unwrap_or(false) {
                pool.stop_all().await;
                Ok(json!({ "stopped": "all" }))
            } else {
                let cam = pool.resolve(cam_sel)?;
                cam.client.stop_all().await?;
                Ok(json!({ "stopped": cam.name }))
            }
        }

        "focus" => {
            let cam = pool.resolve(cam_sel)?;
            if args.get("auto").and_then(Value::as_bool) == Some(true) {
                cam.client.focus_auto().await?;
            } else if let Some(d) = args.get("distance_m").and_then(Value::as_f64) {
                cam.client.set_focus_distance(d as f32).await?;
            } else if let Some(v) = args.get("value").and_then(Value::as_f64) {
                let caps = cam.client.state().await.caps;
                let nf = caps.focus.dev_of_unit(v);
                cam.client.set_ptzf(None, None, None, Some(nf)).await?;
            } else {
                bail!("provide auto=true, value (0..1), or distance_m");
            }
            Ok(json!({ "camera": cam.name, "ok": true }))
        }

        "preset" => {
            let cam = pool.resolve(cam_sel)?;
            let action = args.get("action").and_then(Value::as_str).unwrap_or("");
            let slot = args.get("slot").and_then(Value::as_u64).map(|v| v as u8);
            match action {
                "list" => {
                    let list = presets.lock().await.list(&cam.name);
                    Ok(json!({ "camera": cam.name, "presets": list }))
                }
                "save" => {
                    let n = slot.ok_or_else(|| anyhow::anyhow!("slot is required"))?;
                    let pos = cam.client.refresh_position().await?;
                    presets.lock().await.save_preset(&cam.name, n, pos);
                    Ok(json!({ "camera": cam.name, "saved": n, "position": pos }))
                }
                "recall" => {
                    let n = slot.ok_or_else(|| anyhow::anyhow!("slot is required"))?;
                    let pos = presets
                        .lock()
                        .await
                        .get(&cam.name, n)
                        .ok_or_else(|| anyhow::anyhow!("preset {n} is empty"))?;
                    cam.client.set_ptzf(Some(pos.pan), Some(pos.tilt), Some(pos.zoom), None).await?;
                    Ok(json!({ "camera": cam.name, "recalled": n, "position": pos }))
                }
                "remove" => {
                    let n = slot.ok_or_else(|| anyhow::anyhow!("slot is required"))?;
                    presets.lock().await.remove_preset(&cam.name, n);
                    Ok(json!({ "camera": cam.name, "removed": n }))
                }
                other => bail!("unknown preset action: {other}"),
            }
        }

        "configure_image" => {
            let cam = pool.resolve(cam_sel)?;
            let cfg = cam
                .client
                .update_config(|c| {
                    if let Some(m) = args.get("flip_mode").and_then(Value::as_str) {
                        c.flip_mode = match m { "on" => 0, "off" => 1, _ => 2 };
                    }
                    if let Some(m) = args.get("mirror_mode").and_then(Value::as_str) {
                        c.mirror_mode = match m { "on" => 0, "off" => 1, _ => 2 };
                    }
                    if let Some(b) = args.get("backlight_on").and_then(Value::as_bool) {
                        c.backlight_on = b;
                    }
                    if let Some(b) = args.get("brightness_auto").and_then(Value::as_bool) {
                        c.brightness_auto = b;
                    }
                    if let Some(v) = args.get("brightness_level").and_then(Value::as_i64) {
                        c.brightness_level = v;
                    }
                    if let Some(b) = args.get("whitebalance_auto").and_then(Value::as_bool) {
                        c.whitebalance_auto = b;
                    }
                    if let Some(v) = args.get("whitebalance_level").and_then(Value::as_i64) {
                        c.whitebalance_level = v;
                    }
                    if let Some(v) = args.get("exposure_compensation_level").and_then(Value::as_i64) {
                        c.exposure_compensation_level = v;
                    }
                    if let Some(b) = args.get("gamma_auto").and_then(Value::as_bool) {
                        c.gamma_auto = b;
                    }
                    if let Some(v) = args.get("gamma_level").and_then(Value::as_i64) {
                        c.gamma_level = v;
                    }
                    if let Some(b) = args.get("ir_mode_on").and_then(Value::as_bool) {
                        c.ir_mode_on = b;
                    }
                    if let Some(p) = args.get("power_line_frequency").and_then(Value::as_str) {
                        c.power_line_frequency = match p { "50hz" => 0, "60hz" => 1, _ => 2 };
                    }
                    if let Some(v) = args.get("video_format").and_then(Value::as_i64) {
                        c.video_format = v;
                    }
                })
                .await?;
            Ok(json!({ "camera": cam.name, "config": cfg }))
        }

        "osd" => {
            let cam = pool.resolve(cam_sel)?;
            let action = args.get("action").and_then(Value::as_str).unwrap_or("");
            let x = args.get("x").and_then(Value::as_i64).unwrap_or(100);
            let y = args.get("y").and_then(Value::as_i64).unwrap_or(100);
            let w = args.get("width").and_then(Value::as_i64).unwrap_or(400);
            let h = args.get("height").and_then(Value::as_i64).unwrap_or(80);
            match action {
                "clear" => cam.client.osd_clear().await?,
                "text" => {
                    let text = args.get("text").and_then(Value::as_str).unwrap_or("");
                    cam.client.osd_show_text(text, x, y, w, h).await?;
                }
                "square" => {
                    let filled = args.get("filled").and_then(Value::as_bool).unwrap_or(false);
                    cam.client.osd_draw_square(x, y, w, h, filled).await?;
                }
                other => bail!("unknown osd action: {other}"),
            }
            Ok(json!({ "camera": cam.name, "action": action, "ok": true }))
        }

        "crop" => {
            let cam = pool.resolve(cam_sel)?;
            let action = args.get("action").and_then(Value::as_str).unwrap_or("");
            match action {
                "enable" => cam.client.set_hunter_mode(true).await?,
                "disable" => cam.client.set_hunter_mode(false).await?,
                "set" => {
                    let x = args.get("x").and_then(Value::as_i64).unwrap_or(0);
                    let y = args.get("y").and_then(Value::as_i64).unwrap_or(0);
                    let w = args.get("width").and_then(Value::as_i64).unwrap_or(1920);
                    let h = args.get("height").and_then(Value::as_i64).unwrap_or(1080);
                    cam.client.hunter_crop(x, y, w, h).await?;
                }
                "optical_digital" => {
                    let pan = args.get("pan").and_then(Value::as_f64).unwrap_or(0.0) as f32;
                    let tilt = args.get("tilt").and_then(Value::as_f64).unwrap_or(0.0) as f32;
                    let oz = args.get("optical_zoom").and_then(Value::as_f64).unwrap_or(1.0) as f32;
                    let dz = args.get("digital_zoom").and_then(Value::as_f64).unwrap_or(1.0) as f32;
                    cam.client.set_pt_optical_digital(pan, tilt, oz, dz).await?;
                }
                "speakertrack_on" => cam.client.set_speakertrack(true).await?,
                "speakertrack_off" => cam.client.set_speakertrack(false).await?,
                other => bail!("unknown crop action: {other}"),
            }
            Ok(json!({ "camera": cam.name, "action": action, "ok": true }))
        }

        "detect_faces" => {
            let cam = pool.resolve(cam_sel)?;
            cam.client.start_face_detection().await?;
            let wait = args.get("wait_seconds").and_then(Value::as_f64).unwrap_or(1.0).clamp(0.0, 5.0);
            if wait > 0.0 {
                tokio::time::sleep(Duration::from_secs_f64(wait)).await;
            }
            let faces = cam.client.state().await.faces;
            Ok(json!({ "camera": cam.name, "faces": faces }))
        }

        "get_motion" => {
            let cam = pool.resolve(cam_sel)?;
            let include_ascii = args.get("include_ascii").and_then(Value::as_bool).unwrap_or(true);
            let st = cam.client.state().await;
            let Some(m) = st.motion else {
                return Ok(json!({ "camera": cam.name, "motion": null }));
            };
            let ascii = if include_ascii && m.cols > 0 {
                let rows: Vec<String> = m
                    .cells
                    .chunks(m.cols)
                    .map(|row| row.iter().map(|&b| if b { '#' } else { '.' }).collect())
                    .collect();
                Some(rows)
            } else {
                None
            };
            Ok(json!({
                "camera": cam.name,
                "cols": m.cols,
                "rows": m.rows,
                "active_cells": m.active_cells,
                "centroid": m.centroid(),
                "ascii": ascii
            }))
        }

        "led" => {
            let cam = pool.resolve(cam_sel)?;
            if let Some(s) = args.get("call_led").and_then(Value::as_str) {
                let led = match s {
                    "on" => CallLed::On,
                    "off" => CallLed::Off,
                    "blink" => CallLed::Blink,
                    _ => bail!("call_led must be on|off|blink"),
                };
                cam.client.set_call_led(led).await?;
            }
            if let Some(sys) = args.get("system_led").and_then(Value::as_i64) {
                cam.client.set_system_led(sys).await?;
            }
            Ok(json!({ "camera": cam.name, "ok": true }))
        }

        "power" => {
            let cam = pool.resolve(cam_sel)?;
            let on = args.get("on").and_then(Value::as_bool).ok_or_else(|| anyhow::anyhow!("on is required"))?;
            cam.client.power(on).await?;
            Ok(json!({ "camera": cam.name, "power": on }))
        }

        "reboot" => {
            let cam = pool.resolve(cam_sel)?;
            cam.client.reboot().await?;
            Ok(json!({ "camera": cam.name, "rebooting": true }))
        }

        other => bail!("unknown tool: {other}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::doric::{
        DoricClient, NamedCamera, SALUTATION, SOFTWARE_UPDATE_OBSERVER_HASH, SOFTWARE_UPDATER_HASH, dec_uvar, enc_bytes,
        enc_svar, enc_uvar, encode_invocation, method, obs,
    };
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    use tokio::net::{TcpListener, TcpStream};

    async fn mock_pool() -> CameraPool {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move {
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
            let mut ci = vec![0u8; intro.len()];
            s.read_exact(&mut ci).await.unwrap();

            let mut rx = Vec::new();
            let mut tmp = [0u8; 256];
            loop {
                match s.read(&mut tmp).await {
                    Ok(0) | Err(_) => break,
                    Ok(n) => rx.extend_from_slice(&tmp[..n]),
                }
                while let Ok(Some((fl, hdr))) = dec_uvar(&rx) {
                    let fl = fl as usize;
                    if rx.len() < hdr + fl { break; }
                    let b = rx[hdr..hdr + fl].to_vec();
                    rx.drain(..hdr + fl);
                    let (svc, u1) = dec_uvar(&b).unwrap().unwrap();
                    let (_oid, u2) = dec_uvar(&b[u1..]).unwrap().unwrap();
                    let (mid, _) = dec_uvar(&b[u1 + u2..]).unwrap().unwrap();
                    if svc == 0 { continue; }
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
                            for v in [0, 0, 4128, 4200] {
                                enc_svar(v, &mut pp);
                            }
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_POSITION, &pp)).await;
                        }
                        method::CONFIGURE => {
                            let _ = s.write_all(&encode_invocation(1, 1, obs::ON_CONFIG_COMPLETE, &[])).await;
                        }
                        _ => {}
                    }
                }
            }
        });
        let client = DoricClient::from_io(TcpStream::connect(addr).await.unwrap(), "mock".into()).await.unwrap();
        CameraPool::from_cameras(vec![NamedCamera { id: 1, name: "stage".into(), client }]).unwrap()
    }

    #[tokio::test]
    async fn mcp_initialize_list_and_call() {
        let pool = mock_pool().await;
        let presets = Arc::new(Mutex::new(PresetStore::load(None)));

        let init = handle_rpc(&pool, &presets, &json!({"jsonrpc": "2.0", "id": 1, "method": "initialize"})).await.unwrap();
        assert_eq!(init["result"]["serverInfo"]["name"], "cisco-p60-bridge");

        let list = handle_rpc(&pool, &presets, &json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})).await.unwrap();
        let tools = list["result"]["tools"].as_array().unwrap();
        assert!(tools.iter().any(|t| t["name"] == "configure_image"));
        assert!(tools.iter().any(|t| t["name"] == "osd"));
        assert!(tools.iter().any(|t| t["name"] == "detect_faces"));

        let cfg_call = handle_rpc(
            &pool,
            &presets,
            &json!({
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "configure_image",
                    "arguments": { "camera": "stage", "flip_mode": "on", "backlight_on": true }
                }
            }),
        )
        .await
        .unwrap();
        assert_eq!(cfg_call["result"]["isError"], false);
        let text = cfg_call["result"]["content"][0]["text"].as_str().unwrap();
        assert!(text.contains("\"flip_mode\": 0") && text.contains("\"backlight_on\": true"));

        pool.close_all().await;
    }
}
