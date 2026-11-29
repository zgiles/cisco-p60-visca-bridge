# cisco-p60-visca-bridge

Control one or more **Cisco TelePresence Precision 60 (`TTC8-07` / Halley)** PTZ cameras directly over Ethernet — **no Cisco codec, no SSH credentials, and no firmware reflashing required.**

Ships as a single Rust binary (`cisco-p60-bridge`) with:
- **Multi-camera VISCA-TCP & VISCA-over-IP (UDP) bridge** supporting native VISCA camera addressing (`0x81..0x87` + `0x88` broadcast), optional dedicated per-camera ports, PTZ, presets, and Sony VISCA imaging/output controls
- **Built-in MCP (Model Context Protocol) server** over stdio (`cisco-p60-bridge mcp`) exposing PTZ, ISP/output config, OSD, digital crop, face detection, motion grid, and presets
- **Interactive multi-camera TUI** with fine micro-stepping (`STEP`) and continuous (`RAMP`) modes, zoom-aware step scaling, ISP toggles, presets, and a live 28×15 motion radar
- **One-shot CLI commands** (`status`, `goto`, `drive`, `home`, `autofocus`, `config`, `osd`, `crop`, `faces`, `motion`, `led`, `power`, `reboot`, `discover`)
- **Zero-dependency Python 3 sample** (`examples/sample_control.py`) for quick scripting or experimentation

## How it works

Cisco Precision 60 cameras do not speak VISCA natively and do not expose PTZ over SSH (port 22 is PKIX-SSH for Cisco codec X.509 auth). Instead, Cisco codecs control them over **DORIC**, a compact binary RPC protocol carried inside TLS 1.2 on **TCP port 13496** (`HalleyController` / `HalleyObserver`).

Right after TLS 1.2 completes, the camera immediately sends its 143-byte `DORIC\n\x1b` type introduction advertising its `(tx_hashes, rx_hashes)` interface sets. This client **reads the camera's introduction first and mirrors the swapped `(cam_rx, cam_tx)` sets back**, so it automatically negotiates across Precision 60 firmware revisions (both older `PrecisionHD 1080p 10X` builds and `HC9.15.0.11`) without hardcoding firmware hashes or reflashing the camera.

> **Note:** Treat port 13496 as a trusted-LAN management interface. Precision 60 cameras use self-signed TLS certificates with no client auth, and their daemon can drop port 13496 if hit by malformed/non-TLS probes (e.g. `nmap -sV`) until power-cycled.
>
> **Video output:** Precision 60 cameras output uncompressed video over HDMI and 3G-SDI only (no RTSP/MJPEG stream over Ethernet). Over DORIC, you can still control ISP/output settings (`flip`, `mirror`, `video_format`, exposure, white balance, backlight, IR, digital crop, hardware OSD) and read live 28×15 motion grids and face detection boxes.
>
> **Tip on the HDMI/SDI IP overlay:** Cameras display their IP address on video output unless they receive an address in `169.254.1.0/24` (the Cisco codec direct-link subnet) or the OSD is cleared.

## Building

### Cargo (Rust 1.87+)
```bash
cargo build --release
./target/release/cisco-p60-bridge --help
```

### Nix / NixOS
```bash
nix run . -- tui 192.168.1.50
# or build the package:
nix build
./result/bin/cisco-p60-bridge --help
```

## Quick start

### 1. Interactive TUI (single or multi-camera)
```bash
# Single camera:
cisco-p60-bridge tui 192.168.1.50 --presets presets.json

# Multiple named cameras (switch with n/N or F1-F7):
cisco-p60-bridge tui stage=192.168.1.50 wide=192.168.1.51 --presets presets.json
```

The TUI defaults to **STEP** mode, using exact `set_ptzf` motor positioning down to ~4–5 native units (~0.1° per step) and automatically scaling pan/tilt steps finer as you zoom in. Press `Tab` to switch to **RAMP** mode for continuous hardware motor sweeps.

| Key | Action |
|---|---|
| Arrow keys / `W A S D` | Pan & Tilt |
| `Shift` + Arrows / `W A S D` | Ultra-fine micro-step (independent of speed/mode) |
| `Q` `E` `Z` `C` | Diagonal pan/tilt |
| `Tab` | Toggle `STEP` (fine) / `RAMP` (continuous) mode |
| `+`/`=` / `-` (`PgUp`/`PgDn`) | Zoom in / out |
| `[` / `]` | Speed / step scale `1..15` |
| `Space` | Immediate STOP |
| `h` / `0` / `Home` | Center pan/tilt + wide zoom |
| `f` / `,` `.` | Autofocus / Focus near & far |
| `1`–`9` | Recall preset |
| `m` then `1`–`9` (or `Shift+1`–`9`) | Save preset (per camera) |
| `v` / `b` / `i` | Cycle flip+mirror / Toggle backlight / Toggle IR |
| `t` / `g` | Enable face detection / Toggle 28×15 motion radar |
| `o` / `l` / `p` | Clear OSD / Cycle call LED / Toggle power |
| `n` / `N` / `F1`–`F7` | Switch active camera (multi-camera mode) |
| `x` / `Esc` / `Ctrl+C` | Stop motors & quit cleanly |

### 2. Multi-camera VISCA-TCP / VISCA-over-IP bridge
```bash
# Single camera on TCP 5678 (raw VISCA + Sony 8-byte VISCA-over-IP):
cisco-p60-bridge bridge 192.168.1.50 --listen 127.0.0.1:5678 --presets presets.json

# Multiple cameras:
# - On 127.0.0.1:5678, VISCA addresses 0x81..0x87 route to cameras 1..7 (0x88 = broadcast)
# - With --per-camera-ports, also binds 5679 (cam1 as 0x81), 5680 (cam2 as 0x81), etc.
cisco-p60-bridge bridge left=192.168.1.50 right=192.168.1.51 \
  --listen 127.0.0.1:5678 \
  --udp 127.0.0.1:52381 \
  --per-camera-ports \
  --presets presets.json
```

Supported VISCA commands & inquiries:
- **Multi-camera addressing:** `0x81..0x87` (replies `0x90..0xF0`), `0x88` broadcast & `AddressSet`
- **PTZ & Focus:** Pan/tilt drive (8 directions + stop), absolute & relative position, home/reset, zoom standard/variable drive & direct (`0x0000..0x4000`), focus drive/direct/auto/manual/one-push
- **Presets:** Memory reset/set/recall (`0..255`, per camera, persisted to `--presets` JSON)
- **Imaging & Output (mapped to DORIC `configure` / OSD / LED):**
  - `CAM_PictureFlip` (`04 66 02/03`) & `CAM_LR_Reverse` (`04 61 02/03`)
  - `CAM_BackLight` (`04 33 02/03`), `CAM_WB` (`04 35 00/05`), `CAM_AE` (`04 39 00/03/0D`)
  - `CAM_Bright` (`04 0D`, `04 4D`), `CAM_ExpComp` (`04 3E`, `04 0E`, `04 4E`)
  - `CAM_ICR` IR mode (`04 01 02/03`), `CAM_Display` OSD off (`04 15 03`), `CAM_Tally` call LED (`7E 01 0A 00 02/03`)
- **System & Safety:** Power on/standby, `IF_Clear`, command cancel, version & state inquiries, auto-stop on TCP client disconnect

### 3. Built-in MCP server (stdio)
Run `cisco-p60-bridge mcp` to expose all cameras to any MCP client:

```json
{
  "mcpServers": {
    "cisco-p60": {
      "command": "cisco-p60-bridge",
      "args": ["mcp", "stage=192.168.1.50", "wide=192.168.1.51", "--presets", "presets.json"]
    }
  }
}
```

Available MCP tools: `list_cameras`, `get_status`, `move_absolute`, `drive`, `home`, `stop`, `focus`, `preset`, `configure_image`, `osd`, `crop`, `detect_faces`, `get_motion`, `led`, `power`, `reboot`.

### 4. One-shot CLI commands
```bash
cisco-p60-bridge status 192.168.1.50
cisco-p60-bridge goto 192.168.1.50 --pan 0.25 --tilt 0.3 --zoom 0.2
cisco-p60-bridge drive 192.168.1.50 --pan -1 --speed 5 --seconds 1.5
cisco-p60-bridge home 192.168.1.50 --zoom-wide
cisco-p60-bridge config 192.168.1.50 --flip on --mirror on --backlight true --plf 60hz
cisco-p60-bridge osd 192.168.1.50 text "LIVE" --x 80 --y 80 --width 300 --height 70
cisco-p60-bridge osd 192.168.1.50 clear
cisco-p60-bridge crop 192.168.1.50 enable
cisco-p60-bridge crop 192.168.1.50 set --x 320 --y 180 --width 1280 --height 720
cisco-p60-bridge faces 192.168.1.50
cisco-p60-bridge motion 192.168.1.50
cisco-p60-bridge led 192.168.1.50 blink
cisco-p60-bridge power 192.168.1.50 on
cisco-p60-bridge discover
```

### 5. Standalone Python 3 sample (zero dependencies)
```bash
python3 examples/sample_control.py 192.168.1.50 status
python3 examples/sample_control.py 192.168.1.50 sweep
python3 examples/sample_control.py 192.168.1.50 goto --pan 0.25 --tilt 0.2 --zoom 0.3
python3 examples/sample_control.py 192.168.1.50 home --zoom-wide
```

## License

MIT — see [LICENSE](LICENSE).
