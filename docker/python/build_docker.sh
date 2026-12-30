#!/usr/bin/env bash
# Build the python-only image from this source tree (context = repo root).
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
docker build -f "$HERE/Dockerfile" -t se3_lio:py "$HERE/../.."
