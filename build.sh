#!/bin/bash
set -e
cd "$(dirname "$0")"
docker run --rm --platform linux/amd64 -h ev3 -v "$PWD":/src -w /src ev3cc make
scp robot robot@ev3dev.local:~/
ssh -t robot@ev3dev.local ./robot "$@"