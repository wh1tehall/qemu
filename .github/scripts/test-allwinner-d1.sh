#!/bin/bash
#
# Smoke test for the allwinner-d1 machine.
#
# Usage: test-allwinner-d1.sh <qemu-system-riscv64> <dtb>...
#
# Checks that the machine is registered, that it rejects a boot without
# firmware, and that the bundled OpenSBI boots on it with each given board
# device tree: OpenSBI must detect the board, the C906 hart and the UART.

set -u

QEMU=$1
shift
TIMEOUT=${BOOT_TIMEOUT:-20}
fail=0

pass() { echo "PASS: $*"; }
die() { echo "FAIL: $*"; fail=1; failed=1; }

if "$QEMU" -M help | grep -q '^allwinner-d1 '; then
    pass "machine allwinner-d1 is registered"
else
    die "machine allwinner-d1 is not registered"
fi

if "$QEMU" -M allwinner-d1,help | grep -q 'boot-mode='; then
    pass "machine has the boot-mode property"
else
    die "machine has no boot-mode property"
fi

out=$("$QEMU" -M allwinner-d1 -display none 2>&1 </dev/null)
if [ $? -ne 0 ] && grep -q 'no boot firmware on the SD card' <<<"$out"; then
    pass "boot without firmware is rejected"
else
    die "boot without firmware: unexpected result: $out"
fi

for dtb in "$@"; do
    name=$(basename "$dtb" .dtb)
    model=$(fdtget "$dtb" / model)
    dir=$(mktemp -d)

    # Boards use different console UARTs, so record all six of them
    serials=()
    for i in 0 1 2 3 4 5; do
        serials+=(-serial "file:$dir/uart$i.log")
    done

    # OpenSBI has no payload to jump to, so QEMU runs until the timeout
    timeout "$TIMEOUT" "$QEMU" -M allwinner-d1 -m 512M -bios default \
        -dtb "$dtb" -display none "${serials[@]}" -no-reboot \
        </dev/null >"$dir/qemu.log" 2>&1
    rc=$?

    # The UART OpenSBI printed its banner on
    uart=$(grep -l 'OpenSBI' "$dir"/uart*.log | head -1)
    tr -d '\r' <"${uart:-/dev/null}" >"$dir/console.log"
    log=$dir/console.log
    platform=$(sed -n 's/^Platform Name *: //p' "$log")

    failed=0
    if [ $rc -ne 124 ]; then
        die "$name: QEMU exited early with status $rc"
    elif [ -z "$uart" ]; then
        die "$name: no OpenSBI output on any UART"
    elif [ "$platform" != "$model" ]; then
        die "$name: OpenSBI did not report platform '$model'"
    elif ! grep -Eq '^Boot HART Base ISA +: rv64imafdc' "$log"; then
        die "$name: OpenSBI did not report the C906 hart"
    elif ! grep -Eq '^Platform Console Device +: uart8250' "$log"; then
        die "$name: OpenSBI did not find the UART"
    else
        pass "$name: OpenSBI boots on '$model' ($(basename "$uart" .log))"
    fi
    if [ $failed -ne 0 ]; then
        echo "---- $name output ----"
        cat "$dir/qemu.log" "$log"
        echo "----------------------"
    fi
    rm "$dir"/*.log
    rmdir "$dir"
done

exit $fail
