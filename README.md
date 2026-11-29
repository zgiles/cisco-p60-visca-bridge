# cisco-p60-visca-bridge

Control **Cisco TelePresence Precision 60 (`TTC8-07` / Halley)** PTZ cameras directly over Ethernet — **no Cisco codec, no SSH credentials, and no firmware reflashing required.**

Ships as a single Rust binary (`cisco-p60-bridge`) with:
- **VISCA-TCP & VISCA-over-IP (UDP) bridge** for OBS, hardware/software PTZ controllers, and broadcast switchers
- **Built-in interactive TUI** with fine micro-stepping (`STEP`) and continuous (`RAMP`) modes, zoom-aware step scaling, presets, LED/power controls, and live position bars
- **One-shot CLI commands** (`status`, `goto`, `drive`, `home`, `autofocus`, `osd-clear`, `led`, `power`, `reboot`, `discover`)
- **Zero-dependency Python 3 sample** (`examples/sample_control.py`) for quick scripting or experimentation

## How it works

Cisco Precision 60 cameras do not speak VISCA natively and do not expose PTZ over SSH (port 22 is PKIX-SSH for Cisco codec X.509 auth). Instead, Cisco codecs control them over **DORIC**, a compact binary RPC protocol carried inside TLS 1.2 on **TCP port 13496** (`HalleyController` / `HalleyObserver`).

Right after TLS 1.2 completes, the camera immediately sends its 143-byte `DORIC\n\x1b` type introduction advertising its `(tx_hashes, rx_hashes)` interface sets. This client **reads the camera's introduction first and mirrors the swapped `(cam_rx, cam_tx)` sets back**, so it automatically negotiates across Precision 60 firmware revisions (both older `PrecisionHD 1080p 10X` builds and `HC9.15.0.11`) without hardcoding firmware hashes or reflashing the camera.

> **Note:** Treat port 13496 as a trusted-LAN management interface. Precision 60 cameras use self-signed TLS certificates with no client auth, and their daemon can drop port 13496 if hit by malformed/non-TLS probes (e.g. `nmap -sV`) until power-cycled.
>
> **Tip on the HDMI/SDI IP overlay:** Cisco Precision 60 cameras display their IP address on video output unless they receive an address in `169.254.1.0/24` (the Cisco codec direct-link subnet) or the OSD is cleared.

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

### 1. Interactive TUI (no VISCA client needed)
```bash
cisco-p60-bridge tui 192.168.1.50 --presets presets.json
```

The TUI defaults to **STEP** mode, which uses exact `set_ptzf` motor positioning down to ~4–5 native units (~0.1° per step) and automatically scales pan/tilt steps finer as you zoom in. Press `Tab` to switch to **RAMP** mode for continuous hardware motor sweeps.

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
| `m` then `1`–`9` (or `Shift+1`–`9`) | Save preset |
| `o` / `l` / `p` | Clear OSD / Cycle call LED / Toggle power |
| `x` / `Esc` / `Ctrl+C` | Stop motors & quit cleanly |

### 2. VISCA-TCP / VISCA-over-IP bridge
```bash
# Raw TCP VISCA + Sony 8-byte VISCA-over-IP over TCP on 127.0.0.1:5678:
cisco-p60-bridge bridge 192.168.1.50 --listen 127.0.0.1:5678 --presets presets.json

# Also enable UDP Sony VISCA-over-IP on port 52381:
cisco-p60-bridge bridge 192.168.1.50 --listen 127.0.0.1:5678 --udp 127.0.0.1:52381
```

Point any VISCA-over-TCP (raw `8x ... FF` or Sony 8-byte framed) or VISCA-over-IP (UDP) controller at the listening address.

Supported VISCA commands:
- Pan/tilt continuous drive (8 directions + stop), absolute & relative positioning, home/reset
- Zoom standard/variable drive and direct positioning (`0x0000..0x4000`)
- Focus drive, direct positioning, auto/manual/one-push
- Memory presets (`0..255`, persisted to `--presets` JSON file)
- Power on/standby, `IF_Clear`, address set, command cancel
- Inquiries: pan/tilt position, zoom, focus, focus mode, power, version
- Auto-stops camera movement if a driving TCP client disconnects

### 3. One-shot CLI commands
```bash
cisco-p60-bridge status 192.168.1.50
cisco-p60-bridge goto 192.168.1.50 --pan 0.25 --tilt 0.3 --zoom 0.2
cisco-p60-bridge drive 192.168.1.50 --pan -1 --speed 5 --seconds 1.5
cisco-p60-bridge home 192.168.1.50 --zoom-wide
cisco-p60-bridge autofocus 192.168.1.50
cisco-p60-bridge osd-clear 192.168.1.50
cisco-p60-bridge led 192.168.1.50 blink
cisco-p60-bridge power 192.168.1.50 on
cisco-p60-bridge discover
```

### 4. Standalone Python 3 sample (zero dependencies)
```bash
python3 examples/sample_control.py 192.168.1.50 status
python3 examples/sample_control.py 192.168.1.50 sweep
python3 examples/sample_control.py 192.168.1.50 goto --pan 0.25 --tilt 0.2 --zoom 0.3
python3 examples/sample_control.py 192.168.1.50 home --zoom-wide
```

## License

MIT — see [LICENSE](LICENSE).
