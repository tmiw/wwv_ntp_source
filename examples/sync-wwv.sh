#!/usr/bin/env bash

# Run with clock-setting privileges and access to the user's PipeWire session:
# sudo env PIPEWIRE_RUNTIME_DIR="$XDG_RUNTIME_DIR" ./examples/sync-wwv.sh
# Pass a frequency file as the first argument to use a different search order.

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
frequency_file=${1:-"$script_dir/wwv-frequencies.txt"}
wwv=${WWV_BIN:-"$script_dir/../build/src/wwv"}
pipewire_source=${WWV_PIPEWIRE_SOURCE:-flex1500-client-rx}
rig_host=${WWV_RIG_HOST:-127.0.0.1}
rig_port=${WWV_RIG_PORT:-4532}

if (( $# > 1 )); then
    printf 'Usage: %s [FREQUENCY_FILE]\n' "${0##*/}" >&2
    exit 1
fi
if [[ ! -x "$wwv" ]]; then
    printf 'Decoder is not executable: %s\n' "$wwv" >&2
    exit 1
fi
if [[ ! -f "$frequency_file" || ! -r "$frequency_file" ]]; then
    printf 'Cannot read frequency file: %s\n' "$frequency_file" >&2
    exit 1
fi

frequencies=()
while IFS= read -r line || [[ -n "$line" ]]; do
    line=${line%%#*}
    if [[ "$line" =~ ^[[:space:]]*([1-9][0-9]*)[[:space:]]*$ ]]; then
        frequencies+=("${BASH_REMATCH[1]}")
    elif [[ "$line" =~ [^[:space:]] ]]; then
        printf 'Expected a frequency in Hz in %s: %s\n' "$frequency_file" "$line" >&2
        exit 1
    fi
done < "$frequency_file"

if (( ${#frequencies[@]} == 0 )); then
    printf 'No frequencies in %s\n' "$frequency_file" >&2
    exit 1
fi

tune_wwv() (
    local frequency=$1 reply command
    # Send the rigctld commands directly to the FLEX client.
    exec 3<>"/dev/tcp/$rig_host/$rig_port" || return 1
    for command in "F $frequency" "M AM 6000"; do
        printf '%s\n' "$command" >&3 || return 1
        if ! IFS= read -r -t 10 reply <&3; then
            printf 'No rig response to %s\n' "$command" >&2
            return 1
        fi
        if [[ "$reply" != 'RPRT 0' ]]; then
            printf 'Rig rejected %s: %s\n' "$command" "$reply" >&2
            return 1
        fi
    done
)

for frequency in "${frequencies[@]}"; do
    printf 'Trying WWV at %s Hz in AM for up to five minutes\n' "$frequency"
    if ! tune_wwv "$frequency"; then
        continue
    fi
    "$wwv" --pipewire "$pipewire_source" --timeout 300 \
        --fade-recovery --combine-partials --set-clock
    status=$?
    if (( status == 0 )); then
        message="WWV clock sync succeeded on $frequency Hz"
        printf '%s\n' "$message"
        logger -t rf-time-sync -- "$message"
        exit 0
    fi
    if (( status >= 128 )); then
        exit "$status"
    fi
done

printf 'WWV did not set the clock on any listed frequency.\n' >&2
exit 1
