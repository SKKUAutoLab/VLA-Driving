#!/usr/bin/env bash
# Local Ollama runtime for the driving studio.
set -euo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
RUNTIME="$WS/.ollama-runtime"
LOCAL_CHAT="http://127.0.0.1:11434"
MODEL="exaone3.5:7.8b"

model_available() {
  curl -fsS --max-time 3 -H 'Content-Type: application/json' \
    -d "{\"model\":\"$MODEL\"}" "${1%/}/api/show" >/dev/null 2>&1
}

start_local() {
  if curl -fsS --max-time 2 "$LOCAL_CHAT/api/version" >/dev/null 2>&1; then
    return
  fi
  local binary="$RUNTIME/bin/ollama"
  if [ ! -x "$binary" ]; then
    binary=$(command -v ollama) || { echo "Ollama 설치 필요: ./install.sh --chat-only" >&2; return 1; }
  fi
  local log_dir="${COURSE_VLA_LOG_DIR:-$WS/data/log}"
  mkdir -p "$log_dir"
  (
    flock -w 20 9
    if curl -fsS --max-time 2 "$LOCAL_CHAT/api/version" >/dev/null 2>&1; then exit 0; fi
    OLLAMA_HOST=127.0.0.1:11434 setsid "$binary" serve </dev/null >>"$log_dir/ollama.log" 2>&1 9>&- &
    local pid=$!
    for _ in $(seq 1 20); do
      if curl -fsS --max-time 2 "$LOCAL_CHAT/api/version" >/dev/null 2>&1; then exit 0; fi
      if ! kill -0 "$pid" 2>/dev/null; then break; fi
      sleep 0.5
    done
    echo "Ollama 시작 실패: $log_dir/ollama.log" >&2
    exit 1
  ) 9>"$log_dir/ollama.lock"
}

install_local() {
  if ! command -v ollama >/dev/null && [ ! -x "$RUNTIME/bin/ollama" ] &&
     ! curl -fsS --max-time 2 "$LOCAL_CHAT/api/version" >/dev/null 2>&1; then
    local arch stage
    case "$(uname -m)" in
      x86_64) arch=amd64 ;;
      aarch64) arch=arm64 ;;
      *) echo "Ollama 패키지를 지원하지 않는 아키텍처입니다." >&2; return 1 ;;
    esac
    command -v zstd >/dev/null || { echo "Ollama 압축 해제에 zstd가 필요합니다." >&2; return 1; }
    stage=$(mktemp -d "$WS/.ollama-install.XXXXXX")
    if ! curl --proto '=https' --fail --location --show-error --progress-bar \
        "https://ollama.com/download/ollama-linux-$arch.tar.zst" | tar --zstd -xf - -C "$stage" ||
       [ ! -x "$stage/bin/ollama" ]; then
      rm -rf -- "$stage"
      echo "Ollama 다운로드 또는 압축 해제 실패" >&2
      return 1
    fi
    mv -T -- "$stage" "$RUNTIME"
  fi
  start_local
  if ! model_available "$LOCAL_CHAT"; then
    echo "== EXAONE 모델 다운로드 ($MODEL)"
    curl -fSs -H 'Content-Type: application/json' \
      -d "{\"model\":\"$MODEL\",\"stream\":false}" "$LOCAL_CHAT/api/pull"
    echo
  fi
  model_available "$LOCAL_CHAT"
  echo "Ollama 및 $MODEL 준비 완료"
}

case "${1:-}" in
  install) install_local ;;
  start) start_local && model_available "$LOCAL_CHAT" ;;
  check) model_available "$LOCAL_CHAT" ;;
  *) echo "사용법: $0 install | start | check" >&2; exit 2 ;;
esac
