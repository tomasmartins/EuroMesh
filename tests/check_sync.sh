#!/bin/sh
# Verify that the copied shared files match the canonical ones in
# EuroMeshGateway/src.
cd "$(dirname "$0")/.." || exit 1

fail=0

# same DIR file...
same() {
    dir=$1; shift
    for f in "$@"; do
        if ! cmp -s "EuroMeshGateway/src/$f" "$dir/$f"; then
            echo "out of sync: $dir/$f" >&2
            fail=1
        fi
    done
}

COMMON="emesh_frame.h emesh_frame.c emesh_packet_types.h ack_packet.h ack_packet.c
        emesh_airtime.h emesh_airtime.c"

same EuroMeshRelay/src $COMMON neighbour_adv.h neighbour_adv.c dedup.h dedup.c
same EuroMeshNode/src  $COMMON emesh_crypto.h emesh_crypto.c emesh_secure.h \
     emesh_secure.c emesh_app.h emesh_app.c emesh_telemetry.h

[ "$fail" -eq 0 ] && echo "shared files in sync"
exit "$fail"
