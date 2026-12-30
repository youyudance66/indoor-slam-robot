#!/usr/bin/env bash
# Own just this navigation session's Agent. The supervisor never sends motion.
set -eu
session=$1
launcher=$2
port=$3
tickets=$4
pid=
stop_agent() {
    [[ -n "$pid" ]] || return 0
    kill -TERM "$pid" 2>/dev/null || true
    for ((i=0; i<20; i++)); do
        kill -0 "$pid" 2>/dev/null || break
        sleep .05
    done
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    pid=
}
trap stop_agent EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP
start_agent() {
    bash "$launcher" "$port" &
    pid=$!
}
start_agent
seen=
while [[ ! -e "$session/finish" && ! -e "$tickets/finish" ]]; do
    if ! kill -0 "$pid" 2>/dev/null; then
        wait "$pid" || exit $?
        exit 3
    fi
    if [[ -f "$session/agent-restart" ]] && read -r token < "$session/agent-restart" &&
        [[ "$token" =~ ^[a-f0-9]{32}$ && "$token" != "$seen" ]]; then
        seen=$token
        stop_agent
        [[ ! -e "$session/finish" && ! -e "$tickets/finish" ]] || break
        start_agent
        for ((i=0; i<50; i++)); do
            kill -0 "$pid" 2>/dev/null || break
            if ss -H -lunp "sport = :$port" | grep -Fq "pid=$pid,"; then
                printf '%s\n' "$token" > "$session/agent-restarted.tmp"
                mv "$session/agent-restarted.tmp" "$session/agent-restarted"
                break
            fi
            sleep .10
        done
    fi
    sleep .10
done
