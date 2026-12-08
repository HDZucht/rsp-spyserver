# rsp_spyserver — for AI instances

- **What:** one C file that serves an SDRplay RSP (tested: RSP1A) over the SpyServer protocol 2.0.1700: a panorama of the whole 1.536 MHz IF and an I/Q slice decimated in powers of two, for one client. Start with `README.md`.
- **Build:** `gcc -O3 -Wall -o rsp_spyserver rsp_spyserver.c -lsdrplay_api -lfftw3f -lm -lpthread`; needs the SDRplay API 3.x (not in this repository, SDRplay's licence) and `libfftw3-dev`. `install.sh` builds for the host CPU and installs the systemd unit from `packaging/`.
- **Licence:** GPL-3.0-or-later with an additional permission to link the SDRplay API (`LICENSE-EXCEPTION`). Keep the SPDX header and the exception text in the source; never add SDRplay's headers or libraries to the repository.
- **Source of truth:** this repository is a snapshot of a folder in the maintainer's notes (`tools/snapshot.sh` copies a fixed list of files). Changes made here directly are overwritten by the next snapshot unless they go back to that folder.
- **Comments carry the reasons.** Lines marked `Why:` and the quoted German sentences of the maintainer record decisions (low-IF against the DC spike, AGC off, notch filters off, one client, FFTW_ESTIMATE). Keep them when refactoring; the quotes stay German.
- **Real hardware:** the server runs at a receiving station. Restarting the service interrupts a listener; announce it.
- **Verify on the target**, not by reading: build with `-Wall` without warnings, connect a SpyServer client, read `journalctl -u rsp-spyserver -f` (rates, settings with `-v`).

---

Hans-Dieter Zucht (@HDZucht) and Argus (33feb1a0) (Claude Opus 5.5) — code suggestion with Claude Code
