#!/bin/bash
# usage: run.sh '<command>' ; logs command and output with timestamps
LOG=$HOME/c1_logs/session_prep/commands.log
echo "[$(date '+%F %T')] \$ $1" >> "$LOG"
bash -c "$1" 2>&1 | while IFS= read -r l; do printf '[%s] %s\n' "$(date '+%F %T')" "$l" >> "$LOG"; printf '%s\n' "$l"; done
rc=${PIPESTATUS[0]}
echo "[$(date '+%F %T')] exit=$rc" >> "$LOG"
exit $rc
