#!/usr/bin/env bash
# Ensure the local ground-station userspace tailscaled (SOCKS5 127.0.0.1:1055) is running.
# Portable across desktop and outdoor laptop ($HOME-relative defaults, no hardcoded user paths).
set -euo pipefail
umask 077

TS_DIR="${L3_TAILSCALE_DIR:-$HOME/.local/opt/tailscale-1.104.7}"
STATE_DIR="${L3_TAILSCALE_STATE_DIR:-$HOME/.local/state/l3-tailscale}"
SOCKS5_ADDR="${L3_TAILSCALE_SOCKS5:-127.0.0.1:1055}"
STATUS_ONLY=0

while (($#)); do
    case "$1" in
        --tailscale-dir) TS_DIR="$2"; shift 2 ;;
        --state-dir) STATE_DIR="$2"; shift 2 ;;
        --socks5) SOCKS5_ADDR="$2"; shift 2 ;;
        --status) STATUS_ONLY=1; shift ;;
        --help|-h)
            echo "Usage: $(basename "$0") [--tailscale-dir DIR] [--state-dir DIR] [--socks5 HOST:PORT] [--status]"
            exit 0
            ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

TS_DAEMON="$TS_DIR/tailscaled"
TS_CLI="$TS_DIR/tailscale"
SOCK="$STATE_DIR/tailscaled.sock"
STATE_FILE="$STATE_DIR/tailscaled.state"
LOG_FILE="$STATE_DIR/tailscaled.log"
LOCK_FILE="$STATE_DIR/ensure.lock"

if [[ ! -x "$TS_DAEMON" || ! -x "$TS_CLI" ]]; then
    echo "event=local_tailscale_error reason=missing_binaries dir=$TS_DIR" >&2
    exit 1
fi

mkdir -p "$STATE_DIR"
chmod 700 "$STATE_DIR"

is_responsive() {
    [[ -S "$SOCK" ]] && "$TS_CLI" --socket="$SOCK" status --json >/dev/null 2>&1
}

if ((STATUS_ONLY)); then
    if is_responsive; then
        echo "event=local_tailscale_status running=yes socks5=$SOCKS5_ADDR"
        "$TS_CLI" --socket="$SOCK" status
        exit 0
    fi
    echo "event=local_tailscale_status running=no"
    exit 1
fi

exec 9>"$LOCK_FILE"
flock -w 5 9 || {
    echo "event=local_tailscale_busy reason=lock_held" >&2
    exit 1
}

if ! is_responsive; then
    unset HTTP_PROXY HTTPS_PROXY ALL_PROXY NO_PROXY http_proxy https_proxy all_proxy no_proxy
    if [[ -f "$LOG_FILE" ]] && (( $(stat -c%s "$LOG_FILE" 2>/dev/null || echo 0) > 2097152 )); then
        mv -f "$LOG_FILE" "${LOG_FILE}.1"
    fi
    pkill -u "$(id -u)" -f "$SOCK" 2>/dev/null || true
    rm -f "$SOCK"
    nohup "$TS_DAEMON" \
        --tun=userspace-networking \
        --statedir="$STATE_DIR" \
        --state="$STATE_FILE" \
        --socket="$SOCK" \
        --port=0 \
        --socks5-server="$SOCKS5_ADDR" \
        >>"$LOG_FILE" 2>&1 </dev/null &

    for _ in $(seq 1 50); do
        if is_responsive; then
            break
        fi
        sleep 0.2
    done
fi

if ! is_responsive; then
    echo "event=local_tailscale_error reason=socket_timeout log=$LOG_FILE" >&2
    exit 1
fi

echo "event=local_tailscale_ready socks5=$SOCKS5_ADDR socket=$SOCK"
