#!/usr/bin/env bash
# Create wrapper headers for FreeBSD kernel headers a file needs, until it
# gets past preprocessing. Wrappers point at the compat layer.
cd "$(dirname "$0")"
f=$1
for i in $(seq 1 80); do
    miss=$(LINES_MAX=200 ./check.sh "$f" | grep -oE 'fatal error: [^:]+: No such' | head -1 | sed 's/fatal error: //; s/: No such//')
    [ -z "$miss" ] && break
    case "$miss" in
        sys/*|vm/*|machine/*|x86/*|dev/pci/*) ;;
        net/*|netinet/*|netinet6/*|net80211/*)
            mkdir -p "include/$(dirname "$miss")"
            echo "/* Not used by the Redox graphics stack (LinuxKPI list.h includes it). */" > "include/$miss"
            echo "empty $miss"; continue ;;
        *) echo "STOP: needs $miss"; exit 1 ;;
    esac
    mkdir -p "include/$(dirname "$miss")"
    case "$miss" in
        vm/*) printf '#include <redox/vm.h>\n' > "include/$miss" ;;
        machine/bus.h|sys/bus.h|sys/rman.h|machine/resource.h|sys/interrupt.h) printf '#include <redox/bus.h>\n' > "include/$miss" ;;
        *) printf '#include <redox/misc.h>\n' > "include/$miss" ;;
    esac
    echo "stub $miss"
done
