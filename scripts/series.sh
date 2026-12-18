#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
for scenario in T1 T2 T3 T4 T5_off T5_once T5_stable; do
    bash scripts/run.sh "$scenario"
    sleep 3
done
