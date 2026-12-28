#!/bin/sh
# Runs all tests on a computer, without a Flipper. Needs a C compiler and Python 3.
set -eu
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
case "$(uname)" in
Darwin) loose=-Wl,-undefined,dynamic_lookup ;;
*) loose=-Wl,--unresolved-symbols=ignore-all ;;
esac
build() { ${CC:-cc} -O2 -std=gnu11 -w -Istub "$loose" -o "$out/$1" "$1.c" -lm; }
run() { # name, command...: the output is only shown when something fails
    name=$1; shift
    if ("$@") >"$out/log" 2>&1; then echo "ok      $name"; else cat "$out/log"; echo "FAILED  $name"; exit 1; fi
}
build monitor_test
build simulate
run "monitor: real messages, set temperature, all pages" "$out/monitor_test" messages.txt
sim() { cd "$out" && ./simulate "$@"; } # it writes its recording to the current folder
for mode in scan listen wrong carrier keys; do run "sniffer: $mode" sim $mode; done
run "sniffer: packets at 76.8 kbit/s" sim packets 1 76800
run "sniffer: packets, radio gives nonsense" sim packets 1 76800 nonsense
run "decoder: simulated messages" python3 test_decode.py
run "decoder: real messages" sh -c 'test "$(python3 ../tools/decode.py messages.txt | grep -c "checksum OK")" = 36'
