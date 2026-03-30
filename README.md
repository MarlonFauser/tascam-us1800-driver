# TASCAM US-1800 macOS Driver (Userspace)

Userspace audio output for the TASCAM US-1800 on modern macOS (including Apple Silicon). The original TASCAM kernel extension is incompatible with current macOS; this project uses IOKit from a small C program plus a Python API and web UI (BlackHole passthrough, test tone, etc.).

## Quick start (UI + API)

```bash
# Install Python deps (see requirements.txt), then from repo root:
cd ui && pnpm install && pnpm dev
```

Opens the Vite UI and starts `tascam_api.py` on port **8420**. The UI proxies `/api` to the backend.

API-only:

```bash
python3 tascam_api.py
# POST /api/test-tone, /api/passthrough, /api/stop — see tascam_api.py
```

`build_driver()` compiles **`tascam_usb`** from **`tascam_usb.c`** on demand (needs `clang`).

Piping raw S24_3LE stereo (advanced):

```bash
./tascam_usb 2 48000 < your.raw
```

## Hardware

Turn **MONITOR MIX** toward **COMPUTER**, and set **MONITOR** / **HEADPHONE** levels as needed.

## Layout

| Piece | Role |
|-------|------|
| `tascam_usb.c` | IOKit isoch OUT; stdin S24_3LE or `--test-tone` |
| `tascam_api.py` | FastAPI: passthrough, test tone, WebSocket stats |
| `capture_blackhole.py` | PortAudio capture from BlackHole → stdout |
| `stereo_to_quad_s24.py` | Optional 2→4ch duplicate before USB |
| `gain_bridge_s24.py` | Float32 → S24 after FFmpeg (AVFoundation path only) |
| `ui/` | Control panel |

## Technical snapshot

| Parameter | Typical value |
|-----------|----------------|
| USB VID/PID | 0x0644 / 0x8030 |
| Format | S24_3LE |
| Passthrough | 48 kHz (see UI / API defaults) |
| Isoch OUT | EP 0x02 |

## Limitations

- Output only (no recording path in this repo)
- Not a CoreAudio device; use BlackHole + this stack for system audio routing
- USB/IOKit may require appropriate permissions on your macOS version
