#!/usr/bin/env bash
# Control runs for the bot regression gate (round NM-AAA-5): for every past bot bug in regress/bugs.tsv, apply the
# patch that disables its fix (regress/controls/<repo>/<bug>.patch) to that repo's checkout, run the bug's scenario
# or test command, and require a TEST failure (a build error does not count), then take the patch back off.
#
#   regress/run-controls.sh [--check] [--repo <repo>] [--bug <id>] [--out <file.jsonl>]
#
#   --check    only test that every selected patch still applies (no build; what CI runs on every push)
#   --repo     nemesis | causeway | battlefield-opfor (default: all three)
#   --bug      one bug id
#   --out      append one JSON line per control run to this file
#
# Checkouts: NEMESIS_DIR (default: this repository), CAUSEWAY_DIR, BFO_DIR (battlefield-opfor). A repo whose
# directory is not set is skipped with a note. Each checkout's files touched by a patch must be clean.
# CONTROLS_LOGS=<dir> keeps each run's cargo log there. A control run builds the repo's tests once per bug; give cargo a target folder of its own (CARGO_TARGET_DIR).
set -u
here=$(cd "$(dirname "$0")" && pwd)
NEMESIS_DIR=${NEMESIS_DIR:-$(cd "$here/.." && pwd)}
export NEMESIS_DIR
CAUSEWAY_DIR=${CAUSEWAY_DIR:-}
BFO_DIR=${BFO_DIR:-}
export CAUSEWAY_DIR BFO_DIR
check=0; only_repo=""; only_bug=""; out=""
while [ $# -gt 0 ]; do
  case "$1" in
    --check) check=1 ;;
    --repo) only_repo=$2; shift ;;
    --bug) only_bug=$2; shift ;;
    --out) out=$2; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
  shift
done
dir_of() {
  case "$1" in
    nemesis) echo "$NEMESIS_DIR" ;;
    causeway) echo "$CAUSEWAY_DIR" ;;
    battlefield-opfor) echo "$BFO_DIR" ;;
  esac
}
fails=0; runs=0; skipped=0
logdir=${CONTROLS_LOGS:-$(mktemp -d)}; mkdir -p "$logdir"
while IFS=$'\t' read -r id repo status fixes scenarios cmd; do
  case "$id" in ''|'#'*) continue ;; esac
  [ -n "$only_repo" ] && [ "$repo" != "$only_repo" ] && continue
  [ -n "$only_bug" ] && [ "$id" != "$only_bug" ] && continue
  if [ "$status" != fixed ]; then echo "SKIP     $id: $status"; skipped=$((skipped + 1)); continue; fi
  dir=$(dir_of "$repo")
  patch="$here/controls/$repo/$id.patch"
  if [ -z "$dir" ]; then skipped=$((skipped + 1)); continue; fi
  if [ ! -f "$patch" ]; then echo "MISSING  $id: no control patch $patch"; fails=$((fails + 1)); continue; fi
  if ! git -C "$dir" apply --check "$patch" 2>/dev/null; then
    echo "STALE    $id: the control patch no longer applies to $dir (re-make it against the current fix)"
    fails=$((fails + 1)); continue
  fi
  if [ $check = 1 ]; then echo "applies  $id"; runs=$((runs + 1)); continue; fi
  git -C "$dir" apply "$patch" || { echo "APPLY    $id failed"; fails=$((fails + 1)); continue; }
  log="$logdir/$id.log"
  (cd "$dir" && bash -c "$cmd") > "$log" 2>&1
  rc=$?
  git -C "$dir" apply -R "$patch" || { echo "REVERT   $id failed: fix $dir by hand"; exit 3; }
  failed=$(grep -E '^test .* \.\.\. FAILED' "$log" | sed -E 's/^test (.*) \.\.\. FAILED/\1/' | tr '\n' ' ')
  if grep -qE '^error(\[E[0-9]+\])?:' "$log" && ! grep -q '^test result' "$log"; then
    verdict=build_error
  elif [ -n "$failed" ] && [ $rc -ne 0 ]; then
    verdict=reproduced
  else
    verdict=not_reproduced
  fi
  runs=$((runs + 1))
  [ "$verdict" = reproduced ] || fails=$((fails + 1))
  printf '%-15s %s: %s\n' "$verdict" "$id" "${failed:-(no test failed)}"
  if [ -n "$out" ]; then
    evidence=$(grep -A1 'panicked at' "$log" | grep -v 'panicked at' | head -1 | tr -d '"\\' | cut -c1-240)
    printf '{"bug":"%s","repo":"%s","verdict":"%s","rc":%d,"failed":"%s","evidence":"%s"}\n' \
      "$id" "$repo" "$verdict" "$rc" "${failed% }" "$evidence" >> "$out"
  fi
done < "$here/bugs.tsv"
[ -n "${CONTROLS_LOGS:-}" ] || rm -rf "$logdir"
echo "controls: $runs run, $fails failed, $skipped skipped (repo checkout not given)"
[ $fails -eq 0 ]
