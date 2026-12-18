#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
if python3 -c 'import coverage' 2>/dev/null; then
    python3 -m coverage run --source=course26 -m unittest discover -s tests -v
    python3 -m coverage report -m
else
    python3 -m unittest discover -s tests -v
    echo 'Для покриття додай python3-coverage'
fi
