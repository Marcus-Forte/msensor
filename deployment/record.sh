#!/usr/bin/env bash
# Record the sensor streams (LiDAR, IMU, camera) of a msensor server into a Docker volume
# by running `remote_recorder` from the msensor image. Meant for the Raspberry Pi.
#
# Ctrl-C (or SIGTERM) stops the recording cleanly and closes the .pbscan file.

set -euo pipefail

ADDRESS="${MSENSOR_ADDRESS:-localhost:50051}"
VOLUME="${MSENSOR_RECORDINGS:-msensor-recordings}"
IMAGE="${MSENSOR_IMAGE:-mdnf1992/msensor}"
NAME=""
PULL=0
LIST=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Records the sensor streams of a msensor server into a volume.

Options:
  -a, --address <host:port>  Sensor server to record [default: $ADDRESS]
  -n, --name <file>          Recording name [default: scan_<timestamp>]
                             (".pbscan" is appended when missing)
  -v, --volume <vol|dir>     Docker named volume, or a host directory when the
                             value contains a "/" [default: $VOLUME]
  -i, --image <image>        msensor image [default: $IMAGE]
  -p, --pull                 Pull the latest image before recording
  -l, --list                 List the recordings in the volume and exit
  -h, --help                 Show this help

Environment: MSENSOR_ADDRESS, MSENSOR_RECORDINGS, MSENSOR_IMAGE set the defaults.

Examples:
  $(basename "$0")                         # record localhost:50051 until Ctrl-C
  $(basename "$0") -a 192.168.1.20:50051 -n lab_test
  $(basename "$0") -v /mnt/ssd/recordings  # store on a mounted disk
  $(basename "$0") --list

Copy a recording out of a named volume:
  docker run --rm -v $VOLUME:/recordings -v "\$PWD":/out debian:sid-slim \\
      cp /recordings/<file>.pbscan /out/
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -a|--address) ADDRESS="${2:?missing value for $1}"; shift 2 ;;
    -n|--name)    NAME="${2:?missing value for $1}"; shift 2 ;;
    -v|--volume)  VOLUME="${2:?missing value for $1}"; shift 2 ;;
    -i|--image)   IMAGE="${2:?missing value for $1}"; shift 2 ;;
    -p|--pull)    PULL=1; shift ;;
    -l|--list)    LIST=1; shift ;;
    -h|--help)    usage; exit 0 ;;
    *) echo "Error: unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
done

command -v docker >/dev/null || { echo "Error: docker is not installed." >&2; exit 1; }

# A value with a "/" is a host directory (must be absolute for docker); anything
# else is a named volume, which Docker creates on first use.
if [[ "$VOLUME" == */* ]]; then
  mkdir -p "$VOLUME"
  VOLUME="$(cd "$VOLUME" && pwd)"
fi
MOUNT="$VOLUME:/recordings"

if [[ $LIST -eq 1 ]]; then
  exec docker run --rm -v "$MOUNT" --entrypoint ls "$IMAGE" -lh /recordings
fi

if [[ -z "$NAME" ]]; then
  NAME="scan_$(date +%Y%m%d_%H%M%S)"
fi
[[ "$NAME" == */* ]] && { echo "Error: --name must not contain '/'." >&2; exit 1; }
[[ "$NAME" == *.pbscan ]] || NAME="$NAME.pbscan"

if [[ $PULL -eq 1 ]]; then
  docker pull "$IMAGE"
fi

echo "Recording $ADDRESS -> $VOLUME:/recordings/$NAME (Ctrl-C to stop)"

# --network host reaches a server on the Pi itself (localhost) and on the LAN.
# --init + docker's signal proxy deliver Ctrl-C/SIGTERM to remote_recorder so it
# closes the file.
exec docker run --rm --init --network host \
  -v "$MOUNT" \
  "$IMAGE" remote_recorder -a "$ADDRESS" -o "/recordings/$NAME"
