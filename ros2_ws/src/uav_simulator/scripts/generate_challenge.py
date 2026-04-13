#!/usr/bin/env python3
import os

def generate_challenge_sdf():
    # Gate Pose: 5m from drone (drone spawns at -3, so gate at 2)
    # Rotation: 1.5708 (90 deg) so the opening faces the drone at X=-3
    gate_x = 2.0
    gate_y = 0.0
    gate_z = 0.5
    gate_yaw = 1.5708

    sdf = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="vlm_challenge">
    
    <physics name="4ms" type="dart">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    
    <scene>
      <ambient>0.8 0.8 0.8 1</ambient>
      <background>0.3 0.4 0.5 1</background>
      <shadows>true</shadows>
    </scene>
    
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- CHALLENGE GATE (Rotated 90 deg to face drone) -->
    <model name="gate_yellow_challenge">
      <static>true</static>
      <pose>{gate_x} {gate_y} {gate_z} 0 0 {gate_yaw}</pose>
      <link name="link">
        <visual name="left"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="right"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="top"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <collision name="c1"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c2"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c3"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry></collision>
      </link>
    </model>

    <!-- REALISTIC TRAFFIC CONE -->
    <model name="traffic_cone">
      <static>false</static>
      <pose>{gate_x} {gate_y} 1.0 0 0 0</pose>
      <link name="link">
        <inertial>
          <mass>1.0</mass>
          <inertia>
            <ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz>
          </inertia>
        </inertial>
        <visual name="base">
          <pose>0 0 0.02 0 0 0</pose>
          <geometry><box><size>0.4 0.4 0.04</size></box></geometry>
          <material><ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse><specular>0.5 0.5 0.5 1</specular></material>
        </visual>
        <visual name="cone_body">
          <pose>0 0 0.25 0 0 0</pose>
          <geometry><cone><radius>0.15</radius><length>0.5</length></cone></geometry>
          <material><ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse><specular>0.5 0.5 0.5 1</specular></material>
        </visual>
        <visual name="white_stripe">
          <pose>0 0 0.3 0 0 0</pose>
          <geometry><cylinder><radius>0.08</radius><length>0.1</length></cylinder></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
        <collision name="col">
          <pose>0 0 0.25 0 0 0</pose>
          <geometry><cylinder><radius>0.15</radius><length>0.5</length></cylinder></geometry>
        </collision>
      </link>
    </model>
    
    <model name="start_pad">
      <static>true</static>
      <pose>-3 0 0.001 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>1 1 0.002</size></box></geometry><material><ambient>0 0.5 0 1</ambient></material></visual>
      </link>
    </model>

  </world>
</sdf>
"""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    target_path = os.path.join(pkg_dir, "worlds", "vlm_challenge.sdf")
    
    with open(target_path, "w") as f:
        f.write(sdf)
    print(f"Generated {target_path}")

if __name__ == "__main__":
    generate_challenge_sdf()
