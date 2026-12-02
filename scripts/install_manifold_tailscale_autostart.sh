#!/usr/bin/env bash
# Install and verify userspace Tailscale boot auto-start + 1-minute watchdog on Manifold 3.
# Safety boundary: ONLY manages userspace tailscaled (network transport); NEVER auto-starts
# any DJI PSDK binary, camera stream, point-cloud recording, or flight-control process.
set -euo pipefail
umask 077

SSH_TARGET="l3-manifold-usb"
SSH_IDENTITY="$HOME/.ssh/id_ed25519_l3"
REMOTE_TS_DIR="/home/dji/.local/opt/tailscale-1.104.7"
REMOTE_STATE_DIR="/home/dji/.local/state/l3-tailscale"
POINT_PORT=9101
VIDEO_PORT=9102
MODE="install"

while (($#)); do
    case "$1" in
        --ssh-target) SSH_TARGET="$2"; shift 2 ;;
        --identity) SSH_IDENTITY="$2"; shift 2 ;;
        --remote-ts-dir) REMOTE_TS_DIR="$2"; shift 2 ;;
        --remote-state-dir) REMOTE_STATE_DIR="$2"; shift 2 ;;
        --point-port) POINT_PORT="$2"; shift 2 ;;
        --video-port) VIDEO_PORT="$2"; shift 2 ;;
        --status-only) MODE="status"; shift ;;
        --uninstall) MODE="uninstall"; shift ;;
        --help|-h)
            cat <<'EOF'
Usage: install_manifold_tailscale_autostart.sh [options]
  --ssh-target HOST      SSH host alias or user@ip (default: l3-manifold-usb)
  --identity FILE        SSH private key (default: ~/.ssh/id_ed25519_l3)
  --remote-ts-dir DIR    Manifold Tailscale directory (default: /home/dji/.local/opt/tailscale-1.104.7)
  --remote-state-dir DIR Manifold Tailscale state dir (default: /home/dji/.local/state/l3-tailscale)
  --point-port PORT      TCP Serve port for L3P1 point stream (default: 9101)
  --video-port PORT      TCP Serve port for H.264 video stream (default: 9102)
  --status-only          Query remote autostart and tailscaled status without modifying files
  --uninstall            Remove autostart entries (leaves tailscaled state intact)
EOF
            exit 0
            ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

for p in "$POINT_PORT" "$VIDEO_PORT"; do
    [[ "$p" =~ ^[1-9][0-9]{0,4}$ ]] && (( p <= 65535 )) || {
        echo "invalid TCP port: $p" >&2
        exit 2
    }
done

SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10)
if [[ -f "$SSH_IDENTITY" ]]; then
    SSH_OPTS+=(-i "$SSH_IDENTITY")
fi

echo "event=manifold_autostart_begin mode=$MODE ssh_target=$SSH_TARGET"

ssh "${SSH_OPTS[@]}" "$SSH_TARGET" bash -s -- \
    "$MODE" "$REMOTE_TS_DIR" "$REMOTE_STATE_DIR" "$POINT_PORT" "$VIDEO_PORT" <<'REMOTE_EOF'
set -euo pipefail
umask 077

MODE="$1"
TS_DIR="$2"
STATE_DIR="$3"
POINT_PORT="$4"
VIDEO_PORT="$5"

BIN_DIR="$HOME/.local/bin"
ENSURE_SCRIPT="$BIN_DIR/ensure_l3_tailscale.sh"
USER_UNIT_DIR="$HOME/.config/systemd/user"
USER_UNIT="$USER_UNIT_DIR/l3-tailscaled.service"
BEGIN_MARK="# BEGIN L3_TAILSCALE_AUTOSTART"
END_MARK="# END L3_TAILSCALE_AUTOSTART"

remove_cron_block() {
    local current filtered
    current="$(crontab -l 2>/dev/null || true)"
    filtered="$(printf '%s\n' "$current" | awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
        $0 == b { skip=1; next }
        $0 == e { skip=0; next }
        !skip { print }
    ')"
    if [[ -n "${filtered//[[:space:]]/}" ]]; then
        printf '%s\n' "$filtered" | crontab -
    else
        crontab -r 2>/dev/null || true
    fi
}

if [[ "$MODE" == "uninstall" ]]; then
    remove_cron_block
    if command -v systemctl >/dev/null 2>&1; then
        systemctl --user disable --now l3-tailscaled.service >/dev/null 2>&1 || true
    fi
    rm -f "$USER_UNIT" "$ENSURE_SCRIPT"
    echo "event=manifold_autostart_uninstalled"
    exit 0
fi

if [[ "$MODE" == "status" ]]; then
    cron_active="no"
    if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet cron 2>/dev/null; then
        cron_active="yes"
    fi
    has_cron="no"
    if crontab -l 2>/dev/null | grep -Fq "$BEGIN_MARK"; then
        has_cron="yes"
    fi
    echo "event=manifold_autostart_check cron_daemon=$cron_active cron_entry=$has_cron script_present=$([[ -x "$ENSURE_SCRIPT" ]] && echo yes || echo no)"
    if [[ -x "$ENSURE_SCRIPT" ]]; then
        "$ENSURE_SCRIPT" --status
    fi
    exit 0
fi

if [[ ! -x "$TS_DIR/tailscaled" || ! -x "$TS_DIR/tailscale" ]]; then
    echo "event=manifold_autostart_error reason=missing_tailscale_binaries dir=$TS_DIR" >&2
    exit 1
fi
if [[ ! -s "$STATE_DIR/tailscaled.state" ]]; then
    echo "event=manifold_autostart_error reason=missing_tailscale_state state=$STATE_DIR/tailscaled.state" >&2
    exit 1
fi

mkdir -p "$BIN_DIR" "$STATE_DIR"
chmod 700 "$STATE_DIR"

cat > "${ENSURE_SCRIPT}.tmp" <<EOF
#!/usr/bin/env bash
# Managed by install_manifold_tailscale_autostart.sh
# Pure network-layer userspace tailscaled supervisor; never starts any DJI PSDK process.
set -euo pipefail
umask 077

TS_DIR="$TS_DIR"
STATE_DIR="$STATE_DIR"
POINT_PORT="$POINT_PORT"
VIDEO_PORT="$VIDEO_PORT"

TS_DAEMON="\$TS_DIR/tailscaled"
TS_CLI="\$TS_DIR/tailscale"
SOCK="\$STATE_DIR/tailscaled.sock"
STATE_FILE="\$STATE_DIR/tailscaled.state"
LOG_FILE="\$STATE_DIR/tailscaled.log"
LOCK_FILE="\$STATE_DIR/ensure.lock"

unset HTTP_PROXY HTTPS_PROXY ALL_PROXY NO_PROXY http_proxy https_proxy all_proxy no_proxy

is_responsive() {
    [[ -S "\$SOCK" ]] && "\$TS_CLI" --socket="\$SOCK" status --json >/dev/null 2>&1
}

ensure_serve_ports() {
    local json_out backend_state serve_out
    json_out="\$("\$TS_CLI" --socket="\$SOCK" status --json 2>/dev/null || true)"
    backend_state="\$(printf '%s' "\$json_out" | tr -d '\n ' | sed -n 's/.*"BackendState":"\([^"]*\)".*/\1/p')"
    if [[ "\$backend_state" != "Running" ]]; then
        return 0
    fi
    serve_out="\$("\$TS_CLI" --socket="\$SOCK" serve status 2>/dev/null || true)"
    if ! printf '%s\n' "\$serve_out" | grep -Fq "127.0.0.1:${POINT_PORT}"; then
        "\$TS_CLI" --socket="\$SOCK" serve --bg --yes --tcp "\$POINT_PORT" "tcp://127.0.0.1:${POINT_PORT}" >/dev/null 2>&1 || true
    fi
    if ! printf '%s\n' "\$serve_out" | grep -Fq "127.0.0.1:${VIDEO_PORT}"; then
        "\$TS_CLI" --socket="\$SOCK" serve --bg --yes --tcp "\$VIDEO_PORT" "tcp://127.0.0.1:${VIDEO_PORT}" >/dev/null 2>&1 || true
    fi
}

print_status() {
    if ! is_responsive; then
        echo "event=manifold_tailscale running=no"
        return 1
    fi
    local json_out backend_state online serve_out s_point s_video
    json_out="\$("\$TS_CLI" --socket="\$SOCK" status --json)"
    backend_state="\$(printf '%s' "\$json_out" | tr -d '\n ' | sed -n 's/.*"BackendState":"\([^"]*\)".*/\1/p')"
    online="\$(printf '%s' "\$json_out" | tr -d '\n ' | sed -n 's/.*"Self":{[^}]*"Online":\([a-z]*\).*/\1/p')"
    serve_out="\$("\$TS_CLI" --socket="\$SOCK" serve status 2>/dev/null || true)"
    s_point="no"
    s_video="no"
    if printf '%s\n' "\$serve_out" | grep -Fq "127.0.0.1:${POINT_PORT}"; then s_point="yes"; fi
    if printf '%s\n' "\$serve_out" | grep -Fq "127.0.0.1:${VIDEO_PORT}"; then s_video="yes"; fi
    echo "event=manifold_tailscale running=yes backend_state=\${backend_state:-unknown} online=\${online:-unknown} serve_${POINT_PORT}=\$s_point serve_${VIDEO_PORT}=\$s_video"
}

if [[ "\${1:-}" == "--status" ]]; then
    print_status
    exit \$?
fi

exec 9>"\$LOCK_FILE"
flock -n 9 || exit 0

if ! is_responsive; then
    if [[ -f "\$LOG_FILE" ]] && (( \$(stat -c%s "\$LOG_FILE" 2>/dev/null || echo 0) > 2097152 )); then
        mv -f "\$LOG_FILE" "\${LOG_FILE}.1"
    fi
    pkill -u "\$(id -u)" -f "\$SOCK" 2>/dev/null || true
    rm -f "\$SOCK"
    nohup "\$TS_DAEMON" \
        --tun=userspace-networking \
        --statedir="\$STATE_DIR" \
        --state="\$STATE_FILE" \
        --socket="\$SOCK" \
        --port=0 \
        >>"\$LOG_FILE" 2>&1 </dev/null &

    for _ in \$(seq 1 50); do
        if is_responsive; then
            break
        fi
        sleep 0.2
    done
fi

if ! is_responsive; then
    echo "event=manifold_tailscale_error reason=socket_timeout log=\$LOG_FILE" >&2
    exit 1
fi

ensure_serve_ports
if [[ "\${1:-}" == "--verbose" ]]; then
    print_status
fi
EOF

chmod 700 "${ENSURE_SCRIPT}.tmp"
mv -f "${ENSURE_SCRIPT}.tmp" "$ENSURE_SCRIPT"

# Primary zero-sudo boot & watchdog persistence via user crontab
if ! command -v crontab >/dev/null 2>&1; then
    echo "event=manifold_autostart_error reason=crontab_missing" >&2
    exit 1
fi

cron_active="unknown"
if command -v systemctl >/dev/null 2>&1; then
    if systemctl is-active --quiet cron 2>/dev/null; then
        cron_active="yes"
    else
        cron_active="no"
    fi
fi

existing_cron="$(crontab -l 2>/dev/null || true)"
cleaned_cron="$(printf '%s\n' "$existing_cron" | awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
    $0 == b { skip=1; next }
    $0 == e { skip=0; next }
    !skip { print }
')"

{
    if [[ -n "${cleaned_cron//[[:space:]]/}" ]]; then
        printf '%s\n' "$cleaned_cron"
    fi
    printf '%s\n' "$BEGIN_MARK"
    printf '@reboot %s >/dev/null 2>&1\n' "$ENSURE_SCRIPT"
    printf '* * * * * %s >/dev/null 2>&1\n' "$ENSURE_SCRIPT"
    printf '%s\n' "$END_MARK"
} | crontab -

# Note: On Manifold 3 factory image, user dji has restricted sudoers and system clock
# is slave-synced by dji_sys from M400 aircraft RTC (updated automatically outdoors via
# GNSS satellites, or indoors when RC Plus 2 / Pilot 2 links once).
utc_now="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
"$ENSURE_SCRIPT" --verbose
echo "event=manifold_autostart_installed cron_daemon=$cron_active manifold_utc=$utc_now dji_psdk_autostart=never"
REMOTE_EOF
