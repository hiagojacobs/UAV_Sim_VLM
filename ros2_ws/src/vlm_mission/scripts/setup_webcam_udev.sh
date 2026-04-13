#!/bin/bash
# Setup udev rule for the downward webcam so it always appears as /dev/webcam_down
# regardless of USB enumeration order.
#
# Usage:
#   1. Plug in ONLY the downward webcam (disconnect ZED or any other camera)
#   2. Run: ./setup_webcam_udev.sh [/dev/videoX]
#      If no argument given, it will list available video devices for you to choose.
#   3. The script creates /etc/udev/rules.d/99-vlm-webcam.rules
#   4. After reboot (or udevadm trigger), /dev/webcam_down will always point to this camera.

set -e

RULE_FILE="/etc/udev/rules.d/99-vlm-webcam.rules"
SYMLINK_NAME="webcam_down"

list_cameras() {
    echo "Available video devices:"
    echo "------------------------"
    for dev in /dev/video*; do
        [ -e "$dev" ] || continue
        name=$(cat /sys/class/video4linux/$(basename "$dev")/name 2>/dev/null || echo "unknown")
        caps=$(v4l2-ctl --device="$dev" --all 2>/dev/null | grep "Device Caps" | head -1 || true)
        if echo "$caps" | grep -q "Video Capture" 2>/dev/null; then
            echo "  $dev  —  $name  [CAPTURE]"
        else
            echo "  $dev  —  $name"
        fi
    done
    echo ""
}

if [ "$1" = "--help" ] || [ "$1" = "-h" ]; then
    echo "Usage: $0 [/dev/videoX]"
    echo ""
    echo "Creates a udev rule so the specified webcam always appears as /dev/$SYMLINK_NAME."
    echo "If no device is given, lists available devices and prompts for selection."
    exit 0
fi

DEVICE="$1"

if [ -z "$DEVICE" ]; then
    list_cameras
    read -rp "Enter the webcam device (e.g. /dev/video0): " DEVICE
fi

if [ ! -e "$DEVICE" ]; then
    echo "Error: $DEVICE does not exist"
    exit 1
fi

VENDOR=$(udevadm info --query=property "$DEVICE" 2>/dev/null | grep "ID_VENDOR_ID=" | cut -d= -f2)
MODEL=$(udevadm info --query=property "$DEVICE" 2>/dev/null | grep "ID_MODEL_ID=" | cut -d= -f2)
SERIAL=$(udevadm info --query=property "$DEVICE" 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d= -f2)
DEV_NAME=$(cat /sys/class/video4linux/$(basename "$DEVICE")/name 2>/dev/null || echo "unknown")

if [ -z "$VENDOR" ] || [ -z "$MODEL" ]; then
    echo "Error: Could not read vendor/model ID from $DEVICE"
    echo "Make sure the webcam is connected and $DEVICE is correct."
    exit 1
fi

echo ""
echo "Detected webcam:"
echo "  Device:    $DEVICE"
echo "  Name:      $DEV_NAME"
echo "  Vendor ID: $VENDOR"
echo "  Model ID:  $MODEL"
[ -n "$SERIAL" ] && echo "  Serial:    $SERIAL"
echo ""

KERNEL_MATCH='KERNEL=="video[0-9]*"'
ATTRS="ATTRS{idVendor}==\"$VENDOR\", ATTRS{idProduct}==\"$MODEL\""

if [ -n "$SERIAL" ]; then
    ATTRS="$ATTRS, ATTRS{serial}==\"$SERIAL\""
fi

RULE="SUBSYSTEM==\"video4linux\", $KERNEL_MATCH, $ATTRS, SYMLINK+=\"$SYMLINK_NAME\", TAG+=\"systemd\""

echo "udev rule to be written:"
echo "  $RULE"
echo ""
echo "This will create /dev/$SYMLINK_NAME -> your webcam"
echo ""
read -rp "Install rule to $RULE_FILE? [Y/n] " CONFIRM

if [ "$CONFIRM" = "n" ] || [ "$CONFIRM" = "N" ]; then
    echo "Aborted."
    exit 0
fi

echo "$RULE" | sudo tee "$RULE_FILE" > /dev/null
echo "Rule written to $RULE_FILE"

sudo udevadm control --reload-rules
sudo udevadm trigger

sleep 1

if [ -L "/dev/$SYMLINK_NAME" ]; then
    TARGET=$(readlink -f "/dev/$SYMLINK_NAME")
    echo ""
    echo "✓ /dev/$SYMLINK_NAME -> $TARGET"
    echo "  Webcam is ready. Launch files will use /dev/$SYMLINK_NAME automatically."
else
    echo ""
    echo "⚠ /dev/$SYMLINK_NAME not found yet. Try unplugging and replugging the webcam,"
    echo "  or reboot. The symlink will appear once udev matches the device."
fi
