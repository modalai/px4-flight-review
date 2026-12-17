#!/bin/bash
# Build the Flight Review Docker image and install a desktop launcher (GNOME and
# other freedesktop desktops) that starts the server when needed and opens it in
# the default browser. Rerun after pulling or changing code to rebuild the image;
# the next launch restarts the server on the new image.
#
#   ./install_local_app.sh              build and install
#   ./install_local_app.sh --uninstall  remove the launcher and stop the server
#                                       (keeps uploaded logs and the image)
set -euo pipefail

REPO=$(cd "$(dirname "$0")" && pwd)
BIN="$HOME/.local/bin/px4-flight-review"
SHARE="$HOME/.local/share/px4-flight-review"
DESKTOP="$HOME/.local/share/applications/px4-flight-review.desktop"

if [ "${1:-}" = "--uninstall" ]; then
	docker rm -f px4-flight-review-local >/dev/null 2>&1 || true
	rm -f "$BIN" "$DESKTOP" "$SHARE/icon.svg" "$SHARE/icon.png"
	update-desktop-database "$HOME/.local/share/applications" 2>/dev/null || true
	echo "Launcher removed. Uploaded logs are still in $SHARE/data;"
	echo "remove the image with: docker rmi px4flightreview"
	exit 0
fi

for cmd in docker curl xdg-open git; do
	command -v "$cmd" >/dev/null || { echo "Missing required command: $cmd" >&2; exit 1; }
done
docker info >/dev/null 2>&1 || { echo "Cannot reach Docker (is it running, and are you in the docker group?)" >&2; exit 1; }

echo "Fetching submodules..."
git -C "$REPO" submodule update --init --recursive

echo "Building the px4flightreview image (needs internet)..."
docker build -t px4flightreview -f "$REPO/app/Dockerfile" "$REPO/app"

echo "Installing the launcher..."
install -Dm755 "$REPO/tools/flight-review-launcher.sh" "$BIN"
install -Dm644 "$REPO/app/plot_app/static/images/px4-icon.svg" "$SHARE/icon.svg"
rm -f "$SHARE/icon.png" # icon of older installs
mkdir -p "$SHARE/data" "$(dirname "$DESKTOP")"
cat > "$DESKTOP" <<EOF
[Desktop Entry]
Type=Application
Name=Flight Review
Comment=Local PX4 Flight Review: ULog analysis and PID tuning
Exec=$BIN
Icon=$SHARE/icon.svg
Terminal=false
Categories=Science;Engineering;
Keywords=PX4;ULog;PID;log;
StartupNotify=false
Actions=stop;

[Desktop Action stop]
Name=Stop Flight Review Server
Exec=$BIN stop
EOF
update-desktop-database "$HOME/.local/share/applications" 2>/dev/null || true

echo
echo "Done. Open 'Flight Review' from the app grid (right-click it to stop the server),"
echo "or run $BIN. Uploaded logs are kept in $SHARE/data."
