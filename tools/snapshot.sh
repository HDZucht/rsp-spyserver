#!/usr/bin/env bash
# Copies rsp_spyserver from HDZ' vault into its git snapshot, curated: only the files on the list below.
#
# Ends:       ~/repos/rsp-spyserver holds what someone outside needs, in English: the server, the licence and its
#             exception, install script and unit, README and CLAUDE.md. None of the station's own notes and
#             scripts (German README, executive summary, probe/, sdr-modus, station-json).
# Ways:       rsync of a fixed include list (everything else excluded, so a new note in the vault folder never
#             leaks into the public repository by default); README.en.md becomes README.md; git status after.
#             SNAPSHOT_DST overrides the target.
# Means:      rsync, git.
# Provides:   CLI: bash tools/snapshot.sh
# Expects:    the target exists as a git repository.
# Ensures:    nothing is committed or pushed; .git survives (checked).
# Fails:      set -e: a missing snapshot folder ends the script.
# Pitfall:    the vault's README.md is the German station notebook; the repository's README.md is README.en.md.
# Tags:       #sdr #build
# Authors:    Hans-Dieter Zucht and Argus (33feb1a0) (Claude Opus 5.5), 2026-12-09, after TCI_transcode/tools/snapshot.sh.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DST="${SNAPSHOT_DST:-$HOME/repos/rsp-spyserver}"
[ -d "$DST/.git" ] || { echo "no git snapshot at $DST"; exit 1; }
rsync -a --delete --exclude .git \
  --include rsp_spyserver.c --include LICENSE --include LICENSE-EXCEPTION --include CLAUDE.md \
  --include install.sh --include .gitignore \
  --include 'packaging/' --include 'packaging/rsp-spyserver.service' \
  --include 'tools/' --include 'tools/snapshot.sh' \
  --exclude '*' \
  "$HERE/" "$DST/"
cp "$HERE/README.en.md" "$DST/README.md"
[ -d "$DST/.git" ] || { echo "SNAPSHOT BROKE .git in $DST"; exit 2; }
git -C "$DST" status --short
