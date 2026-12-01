#!/bin/bash
# 点群の bag からオフラインで SLAM を動かす（ホストで実行）。
#   ./run.sh <入力 bag> <出力名> [設定の yaml]
# 出力は docker/data/output/<出力名>/。出力先がすでにあれば止める（上書きしない）。
# イメージは docker/docker-compose.yml の offline_slam:latest（無ければ作る。コードを直したら
# docker compose -f docker/docker-compose.yml build で作り直す）。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"

usage() {
  echo "使い方: $0 <入力 bag> <出力名> [設定の yaml（既定 config/offline_slam.yaml）]" >&2
  exit 1
}

[ $# -ge 2 ] && [ $# -le 3 ] || usage

INPUT_BAG="$(realpath -e "$1")" || { echo "入力の bag がない: $1" >&2; exit 1; }
NAME="$2"
CONFIG_FILE="$(realpath -e "${3:-${ROOT}/config/offline_slam.yaml}")" || { echo "設定の yaml がない: ${3:-}" >&2; exit 1; }

[ -f "${INPUT_BAG}/metadata.yaml" ] || { echo "bag のフォルダではない（metadata.yaml がない）: ${INPUT_BAG}" >&2; exit 1; }
[ -f "${CONFIG_FILE}" ] || { echo "設定の yaml がファイルではない: ${CONFIG_FILE}" >&2; exit 1; }
case "${NAME}" in
  ""|*/*|.|..) echo "出力名に / は使えない: ${NAME}" >&2; exit 1 ;;
esac

OUT_ROOT="${ROOT}/docker/data/output"
mkdir -p "${OUT_ROOT}"
if [ -e "${OUT_ROOT}/${NAME}" ]; then
  echo "出力先がすでにある（上書きしない）: ${OUT_ROOT}/${NAME}" >&2
  exit 1
fi

export INPUT_BAG CONFIG_FILE
HOST_UID="$(id -u)"
HOST_GID="$(id -g)"
export HOST_UID HOST_GID

exec docker compose -f "${ROOT}/docker/docker-compose.yml" run --rm offline_slam \
  offline_slam /input "/output/${NAME}" /config/offline_slam.yaml
