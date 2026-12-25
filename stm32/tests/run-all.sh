#!/usr/bin/env bash
# tests/run-all.sh [--all] [--only REGEX] [-j N] [OUT]     every line of tests/list.txt; without --all only the quick ones. At most 4 at once.
# --only: just the lines that match, for instance --only "^long +prusa".
# A test is right when the run ends as the list says: "good", or BAD with exactly the named check failing (a finding, or a mistake made on purpose).
# So a simulator that calls everything good fails here too. Ends with 0 when every line came out as listed and nothing was left out.
set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
want=quick; J=4; OUT=; only=.
while [ $# -gt 0 ]; do case $1 in --all) want=all;; --only) only=$2; shift;; -j) J=$2; shift;; *) OUT=$1;; esac; shift; done
[ "$J" -gt 4 ] && J=4
[ -n "$OUT" ] || OUT=$(mktemp -d); mkdir -p "$OUT"; export OUT SIM_WALL=${SIM_WALL:-7200}
one() {
  read -r _ expect machine scenario rest <<< "$1"; local d="$OUT/$machine-$scenario"; [ -n "$rest" ] && d="$d-$(basename "${rest##* }" | sed 's/\..*//')"
  # shellcheck disable=SC2086
  python3 sim/sim run "$machine" --scenario "$scenario" $rest --out "$d" > "$d.log" 2>&1 < /dev/null
  python3 - "$d" "$expect" "$machine $scenario $rest" <<'P'
import json, sys
d, e, n = sys.argv[1:]
try: s = json.load(open(d + "/summary.json"))
except OSError: print(f"WRONG {n:62} did not run: {open(d + '.log').read()[-300:]}"); sys.exit()
bad = [c for c in s["checks"] if not c["ok"]]; got = "good" if s["ok"] else ",".join(c["check"] for c in bad)
print(f"{'right' if got == e else 'WRONG'} {n:62} {'GOOD' if s['ok'] else 'BAD: ' + bad[0]['check'] + ': ' + bad[0]['detail'][:150]}  [{s['cpu_seconds']:.0f} s processor]" + ("" if got == e else f"  (expected {e}, got {got})"))
P
}
export -f one; pat="^quick "; [ $want = all ] && pat="^(quick|long) "
python3 tests/test_physics.py | sed 's/^/physics /' | tee "$OUT/all.txt"
python3 tests/test_hits.py | sed 's/^/frame hits /' | tee -a "$OUT/all.txt"
grep -E "$pat" tests/list.txt | grep -E -- "$only" | xargs -P "$J" -d '\n' -I{} bash -c 'one "$1"' _ {} | tee -a "$OUT/all.txt"
r=$(grep -c '^right' "$OUT/all.txt"); w=$(grep -c '^WRONG' "$OUT/all.txt"); p=$(grep -cE '^(physics|frame hits) +BAD' "$OUT/all.txt"); n=$(grep -c '^NOT RUN' "$OUT/all.txt")
echo "$r as listed, $w not, $n not run, $p checks of the simulator itself bad; runs in $OUT"
[ "$w" = 0 ] && [ "$p" = 0 ] && [ "$n" = 0 ]
