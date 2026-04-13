#!/bin/bash
# Apply PX4 parameters directly via the SITL binary to avoid MAVSDK connection issues

PX4_BIN="../PX4-Autopilot/build/px4_sitl_default/bin/px4-param"

if [ ! -f "$PX4_BIN" ]; then
    echo "Error: PX4-Autopilot binary not found at $PX4_BIN"
    exit 1
fi

echo "Applying VLM parameters directly..."

# Estimation & Control
$PX4_BIN set EKF2_HGT_REF 3
$PX4_BIN set EKF2_EV_CTRL 11
$PX4_BIN set EKF2_GPS_CHECK 0
$PX4_BIN set EKF2_EV_DELAY 10.0
$PX4_BIN set EKF2_EVP_GATE 50.0
$PX4_BIN set EKF2_EVV_GATE 20.0

# Tuning
$PX4_BIN set MPC_XY_P 0.95
$PX4_BIN set MPC_Z_P 1.2
$PX4_BIN set MPC_XY_VEL_P_ACC 1.8
$PX4_BIN set MPC_Z_VEL_P_ACC 5.0
$PX4_BIN set MPC_XY_VEL_MAX 3.0
$PX4_BIN set MPC_Z_VEL_MAX_UP 2.5
$PX4_BIN set MPC_Z_VEL_MAX_DN 1.0
$PX4_BIN set MPC_ACC_HOR 3.0
$PX4_BIN set MPC_ACC_UP_MAX 6.0
$PX4_BIN set MPC_ACC_DOWN_MAX 3.0

# Altitude & Safety
$PX4_BIN set MPC_ALT_MODE 0
$PX4_BIN set MPC_LAND_ALT1 5.0
$PX4_BIN set MPC_LAND_ALT2 2.0
$PX4_BIN set MPC_LAND_SPEED 0.7
$PX4_BIN set NAV_RCL_ACT 0
$PX4_BIN set NAV_DLL_ACT 0
$PX4_BIN set COM_RCL_EXCEPT 4

# Sensors
$PX4_BIN set SYS_HAS_MAG 0
$PX4_BIN set EKF2_MAG_TYPE 5
$PX4_BIN set EKF2_BARO_NOISE 3.5

# Arming & Mission
$PX4_BIN set MIS_TAKEOFF_ALT 1.5
$PX4_BIN set MIS_YAW_TMT 10.0
$PX4_BIN set NAV_ACC_RAD 0.5
$PX4_BIN set COM_ARM_WO_GPS 1
$PX4_BIN set COM_ARM_MAG_STR 0
$PX4_BIN set COM_ARM_MAG_ANG 0
$PX4_BIN set COM_RC_IN_MODE 1
$PX4_BIN set COM_PREARM_MODE 0
$PX4_BIN set COM_ARM_MIS_REQ 0
$PX4_BIN set COM_ARM_CHK_ESCS 0
$PX4_BIN set COM_ARM_IMU_ACC 1.0
$PX4_BIN set COM_ARM_IMU_GYR 0.5

# Set EKF Origin
echo "Setting EKF origin..."
../PX4-Autopilot/build/px4_sitl_default/bin/px4-commander set_ekf_origin 0 0 0 &

echo "Parameters applied successfully."
