#!/bin/bash
set -e
cd "$(dirname "$0")"
HOST="${EV3_HOST:-ev3dev.local}"
docker run --rm --platform linux/amd64 -h ev3 -v "$PWD":/src -w /src ev3cc make
scp robot robot@"$HOST":~/
ssh -t robot@"$HOST" ./robot "$@"
