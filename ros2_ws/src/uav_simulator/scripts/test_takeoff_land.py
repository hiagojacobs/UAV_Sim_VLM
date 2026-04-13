#!/usr/bin/env python3
import asyncio
from mavsdk import System
from mavsdk.action import ActionError

async def print_health(drone):
    async for health in drone.telemetry.health():
        print(f"\n[Health Status]")
        print(f"  - Local Position:  {'✓' if health.is_local_position_ok else '✗'}")
        print(f"  - Global Position: {'✓' if health.is_global_position_ok else '✗'}")
        print(f"  - Home Position:   {'✓' if health.is_home_position_ok else '✗'}")
        print(f"  - Gyrometer:      {'✓' if health.is_gyrometer_calibration_ok else '✗'}")
        print(f"  - Accelerometer:   {'✓' if health.is_accelerometer_calibration_ok else '✗'}")
        print(f"  - Magnetometer:    {'✓' if health.is_magnetometer_calibration_ok else '✗'}")
        print(f"  - Armable:         {'✓' if health.is_armable else '✗'}")
        break

async def run():
    print("=" * 50)
    print("VLM Air Diagnostic Test - Takeoff and Land")
    print("=" * 50)
    
    drone = System()
    print("Connecting to drone...")
    await drone.connect(system_address="udp://:14540")

    print("Waiting for drone to connect...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(f"✓ Drone connected!")
            break

    # Wait for local position first
    print("Waiting for local position estimate...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok:
            print("✓ Local position estimate OK")
            break

    print("Waiting 10s for EKF to stabilize...")
    await asyncio.sleep(10)

    # Diagnostic print
    await print_health(drone)

    print("Attempting to Arm...")
    try:
        await drone.action.arm()
        print("✓ Drone armed!")
    except ActionError as e:
        print(f"✗ Arming failed: {e}")
        print("\nPossible fix: Run './scripts/apply_params.py' or check PX4 console.")
        return

    print("Taking off to 2.0m...")
    try:
        await drone.action.set_takeoff_altitude(2.0)
        await drone.action.takeoff()
        print("✓ Takeoff command sent")
    except ActionError as e:
        print(f"✗ Takeoff failed: {e}")
        return

    # Wait for drone to reach target altitude
    print("Waiting for drone to reach altitude...")
    target_reached = False
    async for position in drone.telemetry.position():
        altitude = abs(position.relative_altitude_m)
        print(f"  Current altitude: {altitude:.2f}m", end='\r')
        if altitude > 1.5:  # Consider reached when > 1.5m
            print(f"\n✓ Reached target altitude: {altitude:.2f}m")
            target_reached = True
            break
    
    if not target_reached:
        print("\n⚠ Warning: Altitude target not reached")
    
    print("Hovering for 10s...")
    await asyncio.sleep(10)
    
    # Print final altitude
    async for position in drone.telemetry.position():
        print(f"Hover altitude: {abs(position.relative_altitude_m):.2f}m")
        break

    print("Landing...")
    try:
        await drone.action.land()
        print("✓ Landing started")
    except ActionError as e:
        print(f"✗ Landing failed: {e}")

    async for in_air in drone.telemetry.in_air():
        if not in_air:
            print("✓ Landed successfully!")
            break

    await asyncio.sleep(2)
    print("Test completed.")

if __name__ == "__main__":
    asyncio.run(run())
