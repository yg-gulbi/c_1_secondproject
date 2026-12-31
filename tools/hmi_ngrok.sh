#!/usr/bin/env bash
# HMI 창 화면을 ngrok 으로 다른 PC 브라우저에서 보게 함 (보기 전용). 끝내기: Ctrl+C (HMI·로봇은 그대로)
#   tools/hmi_ngrok.sh [--fps 10] [--crf 30] [--width 1280 --height 720]     포트는 PORT=8091 처럼
# 처음 한 번: ngrok config add-authtoken <토큰>.  접속 비밀번호: ~/.config/paving_hmi/hmi_ngrok.yml (처음에 만듦)
set -eo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${PORT:-8090}"
POLICY="$HOME/.config/paving_hmi/hmi_ngrok.yml"
NGROK="$(command -v ngrok || echo "$HOME/.local/bin/ngrok")"
"$NGROK" config check >/dev/null 2>&1 || { echo "먼저 토큰 등록: ngrok config add-authtoken <토큰>"; exit 1; }
if ss -ltnH "sport = :$PORT" | grep -q .; then echo "포트 $PORT 를 이미 쓰고 있습니다 (PORT=8091 처럼 바꿔 실행)"; exit 1; fi
if [ ! -f "$POLICY" ]; then
  mkdir -p "$(dirname "$POLICY")"
  ( umask 077; printf 'on_http_request:\n  - actions:\n      - type: basic-auth\n        config:\n          credentials:\n            - "viewer:%s"\n' "$(python3 -c 'import secrets; print(secrets.token_urlsafe(12))')" > "$POLICY" )
fi
python3 "$DIR/hmi_share.py" --port "$PORT" "$@" &
S=$!
trap 'kill $S 2>/dev/null || true' EXIT
trap 'exit 0' INT TERM
sleep 2
kill -0 $S 2>/dev/null || { echo "화면 공유가 켜지지 않았습니다 (위 오류 확인)"; exit 1; }
echo "접속 아이디:비밀번호 → $(sed -n 's/.*- "\(viewer:.*\)"/\1/p' "$POLICY")"
"$NGROK" http "$PORT" --traffic-policy-file "$POLICY"
