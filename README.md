---
title: rsp_spyserver
version: 0.1.0
license: GPL-3.0-or-later WITH LicenseRef-SDRplay-API-exception
---

# rsp_spyserver: an SDRplay RSP as a SpyServer

**rsp_spyserver serves an SDRplay RSP over the SpyServer protocol: a panorama of the whole 1.536 MHz the receiver takes in, and beside it an I/Q slice the client can place anywhere in it, decimated in powers of two.** Over WiFi that is about 2 Mbit/s instead of the 64 Mbit/s of raw samples, so a client on another machine works with real I/Q, the way a KiwiSDR works with audio.

Airspy's own SpyServer is closed source and does not drive an RSP. This is a small reimplementation (one C file, ~640 lines) on top of SDRplay's API.

## Chain

```
RSP1A ─USB─ SDRplay API 3.x (sdrplay.service) ─ rsp_spyserver (TCP 5555) ─ LAN/WiFi ─ client
```

The server reads the RSP at 2.048 MS/s (low-IF, see below) with the 1.536 MHz IF filter and computes two streams for one client:

| Stream | How | Rate |
|---|---|---|
| Panorama | FFT of 16384 points (125 Hz per bin), Blackman-Harris, 6 averages → 20 lines/s, the maximum of the bins per pixel, 8 bit | 2048 pixels (client sets it) × 20/s ≈ 0.33 Mbit/s |
| I/Q slice | mixer to the requested centre, then Kaiser half-band decimators (80 dB, each as long as its stage needs), 80 % of the output rate usable | stage 5: 64 kS/s → int16 2.0 Mbit/s, uint8 1.0 Mbit/s |

With the panorama running, the receiver follows the panorama window, as in Airspy's server.

## Tested

| Host | System | Client |
|---|---|---|
| Raspberry Pi 4 | Raspberry Pi OS (Debian 13 trixie) | SDR Oxide (interface *SpyServer (VFO)*) |
| ASUS NUC 11 Essential (Atlas Canyon, BNUC11ATKC40002), Intel Celeron N5105 | Ubuntu 24.04.5 LTS | SDR Oxide (interface *SpyServer (VFO)*), from a Mac and through SDR Oxide's web client on an iPad |

SDR++ and GQRX have SpyServer clients of their own; they have not been tried against this server.

Measured on the Raspberry Pi 4 (2026-11-26): I/Q 62.1–62.3 kS/s at 62.5 nominal, FFT 20.0–20.2 lines/s, the 1 MS/s stage at 989.9 kS/s; `rsp_spyserver` 16–18 % of one core and `sdrplay_apiService` 8.5 %, at 31 °C.

## Install

1. Install the SDRplay API 3.x from [sdrplay.com](https://www.sdrplay.com/) (accept its licence). It installs `sdrplay.service`.
2. `sudo apt install build-essential libfftw3-dev`
3. `./install.sh` (or `PORT=5556 ./install.sh`). It builds for this CPU, installs `/usr/local/bin/rsp_spyserver` and the unit `rsp-spyserver`, starts it and shows the log.

By hand:

```
gcc -O3 -Wall -o rsp_spyserver rsp_spyserver.c -lsdrplay_api -lfftw3f -lm -lpthread
./rsp_spyserver -p 5555
```

Log: `journalctl -u rsp-spyserver -f`; with `-v` every setting the client sends is logged.

## Options

| Option | Meaning | Default |
|---|---|---|
| `-p PORT` | TCP port | 5555 |
| `-a off\|5\|50\|100` | the RSP's AGC loop bandwidth in Hz, or off | off |
| `-r 20..59` | fixed IF attenuation in dB while the AGC is off | 40 |
| `-i lowif\|zero` | low-IF (8.192 MS/s at a 2.048 MHz IF, decimated to 2.048 MS/s) or zero-IF (2 MS/s) | lowif |
| `-v` | log every setting | off |

The client sets the gain as an index 0–9; higher means more LNA gain.

## Design decisions

- **SpyServer protocol rather than one of its own:** SDR Oxide, SDR++ and GQRX already have the client. Rejected: rsp_tcp (raw samples, 16+ Mbit/s), a server that sends audio and a waterfall instead of I/Q.
- **Low-IF by default.** In zero-IF the mixer's DC spike sits right under the middle of the I/Q window and eats signals there (at 868.90 MHz the lower tone of wM-Bus telegrams). In low-IF it sits at the IF, outside the band; measured afterwards, the centre is 0.1–1.5 dB above the median.
- **AGC off by default, fixed IF attenuation.** The API's AGC re-sets the IF attenuation in dB steps up to 50 times a second and so modulates carriers; the client sets the gain itself.
- **MW/FM and DAB notch filters off and logged**, so their state is on record rather than assumed.
- **Reported as device type RTL-SDR (3):** the clients know Airspy, Airspy HF+ and RTL; RTL is the type without a gain formula of its own.
- **One client at a time.** A second caller (for example SDR Oxide's *Test connection* while a stream runs) gets the device info with `can_control = 0` and is closed; the running stream is not paused.
- **FFTW_ESTIMATE rather than MEASURE:** MEASURE planned for over 14 s at 100 % CPU on the Pi before the port was open.

## Limits

- One streaming client; no audio (AF) mode.
- The panorama is 8 bit, as in every open client.
- Only the first RSP found is used. Tested with an RSP1A; the notch settings are applied to the RSP1A only, other RSP models start with the API defaults and are untested.

## Licence

GPL-3.0-or-later with an additional permission to link the SDRplay API (files `LICENSE`, `LICENSE-EXCEPTION`). The SDRplay API is SDRplay's and is not part of this repository. "SpyServer" is Airspy's protocol; rsp_spyserver is compatible with it and not made by or affiliated with Airspy or SDRplay.

---

Hans-Dieter Zucht (@HDZucht) and Argus (33feb1a0) (Claude Opus 5.5) — code suggestion with Claude Code
