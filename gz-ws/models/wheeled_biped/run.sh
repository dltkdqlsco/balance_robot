#!/usr/bin/env bash
cd "$(dirname "$0")" || exit 1
export GZ_SIM_RESOURCE_PATH="$PWD:${GZ_SIM_RESOURCE_PATH:-}"
case "${1:-stand}" in
check) gz sdf -k stand.sdf && gz sdf -k free.sdf;;
stand|free) gz sim -r "${1:-stand}.sdf";;
esac
