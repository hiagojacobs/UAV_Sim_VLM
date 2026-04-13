#!/bin/bash
# Con la simulación EN MARCHA, descubre los topics de imagen en gz y arranca el bridge.
# Ejecutar en otra terminal después de launch_vlm.sh (con el dron ya visible).

set -e

if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi
export GZ_IP="${GZ_IP:-127.0.0.1}"

if ! command -v ros2 &>/dev/null; then
    echo "ROS 2 no encontrado. source /opt/ros/humble/setup.bash"
    exit 1
fi
if ! ros2 pkg list 2>/dev/null | grep -q ros_gz_image; then
    echo "ros_gz_image no encontrado. sudo apt install ros-humble-ros-gz-image"
    exit 1
fi

QOS="--ros-args -p qos:=sensor_data"

echo "Listando topics de imagen en Gazebo..."
if command -v gz &>/dev/null; then
    GZ_TOPICS=$(gz topic -l 2>/dev/null | grep -i image || true)
    if [ -n "$GZ_TOPICS" ]; then
        echo "Topics de imagen en Gazebo:"
        echo "$GZ_TOPICS" | while read -r t; do echo "  $t"; done
        DOWN_TOPIC=$(echo "$GZ_TOPICS" | grep -E "down_camera|camera_down" | head -1)
        # Cámara delantera: cualquiera que tenga camera_link y no sea down
        FWD_TOPIC=$(echo "$GZ_TOPICS" | grep -E "camera_link|model.*camera" | grep -v down_camera | head -1)
    fi
fi

if [ -z "$DOWN_TOPIC" ]; then
    DOWN_TOPIC="/model/x500_vlm_0/link/down_camera_link/sensor/camera_down/image"
    echo "Usando topic por defecto para cámara inferior: $DOWN_TOPIC"
fi
if [ -z "$FWD_TOPIC" ]; then
    FWD_TOPIC="/model/x500_vlm_0/link/camera_link/sensor/IMX214/image"
    echo "Usando topic por defecto para cámara delantera: $FWD_TOPIC"
fi

echo ""
echo "Arrancando bridges (en segundo plano)..."
echo "Nota: ambas cámaras tienen <topic> explícito en el SDF, usando topic directo."
ros2 run ros_gz_image image_bridge /camera/down/image_raw $QOS &
ros2 run ros_gz_image image_bridge /camera/forward/image_raw $QOS &
echo "Listo. Prueba: ros2 topic hz /camera/down/image_raw"
echo "         y:    ros2 topic hz /camera/forward/image_raw"
echo "Visor: ./scripts/view_cameras.sh"
