#!/usr/bin/env bash

# Run as the desktop user in the WSJT-X and PipeWire session.
# Usage: ./examples/wwv-session.sh [FREQUENCY_FILE]

if (( $# > 1 )); then
    printf 'Usage: %s [FREQUENCY_FILE]\n' "${0##*/}" >&2
    exit 1
fi

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
state_dir=${XDG_STATE_HOME:-"$HOME/.local/state"}/rf-time-sync
radio_state="$state_dir/radio-state"
rig_host=${WWV_RIG_HOST:-127.0.0.1}
rig_port=${WWV_RIG_PORT:-4532}
pipewire_runtime=${PIPEWIRE_RUNTIME_DIR:-${XDG_RUNTIME_DIR:-}}

if [[ -z "$pipewire_runtime" ]]; then
    printf 'Set XDG_RUNTIME_DIR or PIPEWIRE_RUNTIME_DIR for the PipeWire session.\n' >&2
    exit 1
fi

umask 077
mkdir -p -- "$state_dir" || exit 1
exec 9>"$state_dir/session.lock" || exit 1
if ! flock -n 9; then
    printf 'Another WWV session is running.\n' >&2
    exit 1
fi
if [[ -e "$radio_state" ]]; then
    printf 'A previous session is saved in %s.\n' "$radio_state" >&2
    exit 1
fi

# Ask for credentials before closing WSJT-X. The scan runs without a prompt.
sudo -v || exit 1

rig_request() (
    local request=$1 lines=${2:-1} reply
    exec 3<>"/dev/tcp/$rig_host/$rig_port" || return 1
    printf '%s\n' "$request" >&3 || return 1
    for (( i=0; i<lines; ++i )); do
        if ! IFS= read -r -t 10 reply <&3; then
            printf 'No rig response to %s\n' "$request" >&2
            return 1
        fi
        case "$reply" in
            'RPRT 0') ;;
            'RPRT '*)
                printf 'Rig rejected %s: %s\n' "$request" "$reply" >&2
                return 1 ;;
            *) printf '%s\n' "$reply" ;;
        esac
    done
)

frequency=$(rig_request f) || exit 1
mode_info=$(rig_request m 2) || exit 1
mapfile -t mode_lines <<< "$mode_info"
if [[ ! "$frequency" =~ ^[0-9]+$ || ${#mode_lines[@]} != 2 ||
      ! "${mode_lines[0]}" =~ ^[[:upper:]]+$ || ! "${mode_lines[1]}" =~ ^[0-9]+$ ]]; then
    printf 'Could not read the current frequency, mode and bandwidth.\n' >&2
    exit 1
fi
mode=${mode_lines[0]}
bandwidth=${mode_lines[1]}

mapfile -t wsjt_pids < <(pgrep -u "$UID" -x wsjtx)
if (( ${#wsjt_pids[@]} > 1 )); then
    printf 'More than one WSJT-X instance is running.\n' >&2
    exit 1
fi
wsjt_pid=${wsjt_pids[0]:-}
if [[ -n "$wsjt_pid" ]]; then
    mapfile -d '' -t wsjt_command < "/proc/$wsjt_pid/cmdline" || exit 1
    wsjt_executable=$(readlink -f "/proc/$wsjt_pid/exe") || exit 1
    wsjt_directory=$(readlink -f "/proc/$wsjt_pid/cwd") || exit 1
    window=$(wmctrl -lp | awk -v pid="$wsjt_pid" '$3 == pid && !id { id = $1 } END { print id }')
    if [[ ${#wsjt_command[@]} == 0 || -z "$window" ]]; then
        printf 'Could not identify the WSJT-X launch command or window.\n' >&2
        exit 1
    fi
fi

printf '%s\n' "$frequency" "$mode" "$bandwidth" > "$radio_state" || exit 1
scan_pid=
scan_started=false
close_requested=false

cleanup() {
    local status=$? restore_failed=false
    trap - EXIT
    trap '' INT TERM HUP

    if [[ -n "$scan_pid" ]]; then
        kill -TERM "$scan_pid" 2>/dev/null
        wait "$scan_pid" 2>/dev/null
    fi
    if "$scan_started"; then
        rig_request "F $frequency" || restore_failed=true
        rig_request "M $mode $bandwidth" || restore_failed=true
    fi
    if "$restore_failed"; then
        printf 'Could not restore the radio. Saved settings are in %s.\n' "$radio_state" >&2
        exit 1
    fi

    rm -- "$radio_state" || status=1
    if "$close_requested" && ! kill -0 "$wsjt_pid" 2>/dev/null; then
        (
            trap - INT TERM HUP
            cd -- "$wsjt_directory" || exit 1
            exec nohup "$wsjt_executable" "${wsjt_command[@]:1}"
        ) </dev/null >>"$state_dir/wsjtx.log" 2>&1 9>&- &
        local new_pid=$!
        sleep 1
        if ! kill -0 "$new_pid" 2>/dev/null; then
            printf 'WSJT-X failed to restart. See %s/wsjtx.log.\n' "$state_dir" >&2
            status=1
        fi
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

if [[ -n "$wsjt_pid" ]]; then
    close_requested=true
    wmctrl -ic "$window" || exit 1
    for (( attempt=0; attempt<30; ++attempt )); do
        kill -0 "$wsjt_pid" 2>/dev/null || break
        sleep 1
    done
    if kill -0 "$wsjt_pid" 2>/dev/null; then
        printf 'WSJT-X failed to close.\n' >&2
        exit 1
    fi
fi

scan_started=true
sudo -n env PIPEWIRE_RUNTIME_DIR="$pipewire_runtime" \
    WWV_RIG_HOST="$rig_host" WWV_RIG_PORT="$rig_port" \
    WWV_PIPEWIRE_SOURCE="${WWV_PIPEWIRE_SOURCE:-flex1500-client-rx}" \
    bash -c '
        stop_scan() {
            if [[ -n "$child" ]]; then
                kill -TERM -- "-$child" 2>/dev/null
                wait "$child" 2>/dev/null
            fi
            exit 143
        }
        child=
        trap stop_scan TERM INT HUP
        # Put the scan and its decoder in one process group for cleanup.
        setsid "$@" &
        child=$!
        wait "$child"
    ' _ "$script_dir/sync-wwv.sh" "$@" 9>&- &
scan_pid=$!
wait "$scan_pid"
status=$?
scan_pid=
exit "$status"
