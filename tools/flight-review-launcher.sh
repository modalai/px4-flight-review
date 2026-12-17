#!/bin/bash
# Start the local Flight Review container if it is not running (or was started
# from an older image), wait for the server, and open it in the default browser.
# Installed as ~/.local/bin/px4-flight-review by install_local_app.sh.
#
#   px4-flight-review         start if needed and open the browser
#   px4-flight-review stop    stop the server
#
# FLIGHT_REVIEW_PORT (default 5006) and FLIGHT_REVIEW_DATA (default
# ~/.local/share/px4-flight-review/data) override the port and the data folder.

NAME=px4-flight-review-local
IMAGE=px4flightreview
PORT=${FLIGHT_REVIEW_PORT:-5006}
DATA=${FLIGHT_REVIEW_DATA:-$HOME/.local/share/px4-flight-review/data}
URL="http://localhost:${PORT}/"
ICON="$HOME/.local/share/px4-flight-review/icon.png"

say() {
	echo "$1" >&2
	command -v notify-send >/dev/null && notify-send -i "$ICON" "Flight Review" "$1"
}
fail() { say "$1"; exit 1; }
answers() { curl -s -o /dev/null --max-time 2 "$URL"; }

if [ "$1" = "stop" ]; then
	if docker inspect "$NAME" >/dev/null 2>&1; then
		docker rm -f "$NAME" >/dev/null && say "Server stopped."
	else
		say "Server was not running."
	fi
	exit 0
fi

docker info >/dev/null 2>&1 || fail "Cannot reach Docker. Is it running, and are you in the docker group?"
image_id=$(docker image inspect -f '{{.Id}}' "$IMAGE" 2>/dev/null) \
	|| fail "Docker image '$IMAGE' not found. Run install_local_app.sh in the flight review repo."

running=$(docker inspect -f '{{.State.Running}} {{.Image}}' "$NAME" 2>/dev/null)
if [ "$running" != "true $image_id" ]; then
	# not running, or running an older image: (re)start it
	docker rm -f "$NAME" >/dev/null 2>&1
	if answers; then
		# something else (e.g. run_local.sh) already serves this port: use it
		xdg-open "$URL"
		exit 0
	fi
	mkdir -p "$DATA"
	docker run -d --rm --name "$NAME" \
		-p "127.0.0.1:${PORT}:${PORT}" -e PORT="$PORT" \
		-v "$DATA":/opt/service/data \
		"$IMAGE" >/dev/null || fail "Could not start the Flight Review container (is port $PORT in use?)."
fi

for _ in $(seq 120); do
	answers && exec xdg-open "$URL"
	docker inspect "$NAME" >/dev/null 2>&1 || fail "The Flight Review container exited. See: docker logs $NAME"
	sleep 0.5
done
fail "Flight Review did not answer on $URL within a minute. See: docker logs $NAME"
