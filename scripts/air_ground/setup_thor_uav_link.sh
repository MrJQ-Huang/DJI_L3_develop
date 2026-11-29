#!/usr/bin/env bash
set -euo pipefail
umask 077
uav=192.168.1.11
at128=192.168.1.202
pin='ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIKfI7CQTX+rkn9wqBwm3+u026ZJcV5TeYxh5lPeWS68l'
fingerprint='SHA256:VNLRv56gPtUwzC9I2jtDTBH5MGDrDJabzPDCt96rusY'
root="$(realpath "$(dirname "${BASH_SOURCE[0]}")/../..")"
key="$HOME/.ssh/p450_thor_ed25519"
known="$HOME/.ssh/known_hosts"
generate=false

while (($#)); do
    case "$1" in
        --key) key="${2:?--key requires a path}"; shift ;;
        --known-hosts) known="${2:?--known-hosts requires a path}"; shift ;;
        --generate-key) generate=true ;;
        -h|--help)
            printf '%s\n' 'Usage: setup_thor_uav_link.sh [--key PATH] [--known-hosts PATH] [--generate-key]'
            exit 0 ;;
        *) printf 'Unknown option %s\n' "$1" >&2; exit 2 ;;
    esac
    shift
done
key="$(realpath -m "$key")"
known="$(realpath -m "$known")"
for path in "$key" "$known"; do
    case "$path" in
        "$root"|"$root"/*) printf 'SSH files must be outside the project: %s\n' "$path" >&2; exit 1 ;;
    esac
done

for host in "$uav" "$at128"; do
    route="$(ip -4 route get "$host")"
    printf '%s\n' "$route"
    device="$(awk '{for(i=1;i<NF;i++) if($i=="dev"){print $(i+1); exit}}' <<<"$route")"
    if [[ -z "$device" || -d "/sys/class/net/$device/wireless" ]] || [[ "$route" == *' via '* ]]; then
        printf 'Expected an on-link wired route to %s\n' "$host" >&2
        exit 1
    fi
done

mkdir -p -m 700 "$(dirname "$known")"
touch "$known"
actual="$(ssh-keygen -lf /dev/stdin <<<"$pin" | awk '{print $2}')"
[[ "$actual" == "$fingerprint" ]] || { printf 'UAV pin fingerprint mismatch\n' >&2; exit 1; }
matches="$(ssh-keygen -F "$uav" -f "$known" | awk '$2=="ssh-ed25519"{print $2" "$3}' | sort -u || true)"
if [[ -z "$matches" ]]; then
    printf '%s %s\n' "$uav" "$pin" >> "$known"
elif [[ "$matches" != "$pin" ]]; then
    printf 'Conflicting UAV ED25519 host key in %s\n' "$known" >&2
    exit 1
fi
printf 'UAV host key %s verified in %s\n' "$fingerprint" "$known"

if [[ ! -e "$key" && "$generate" == true ]]; then
    mkdir -p -m 700 "$(dirname "$key")"
    ssh-keygen -q -t ed25519 -N '' -C 'p450-thor-forced-command' -f "$key"
fi
if [[ ! -f "$key" ]]; then
    printf 'No Thor client key at %s. Supply --key or use --generate-key.\n' "$key" >&2
    exit 1
fi
[[ "$(stat -c '%a' "$key")" == 600 && -O "$key" ]] || {
    printf 'Client key must belong to the Thor user and have mode 600: %s\n' "$key" >&2
    exit 1
}
public_key="$(ssh-keygen -y -P '' -f "$key")"
[[ "$public_key" == ssh-ed25519\ * ]] || { printf 'Expected an Ed25519 client key\n' >&2; exit 1; }
printf 'Restricted authorized_keys entry for the UAV administrator\n'
printf 'restrict,command="/home/amov/MrJQ_develop/p450_perception/aircraft.sh" %s\n' "$public_key"
