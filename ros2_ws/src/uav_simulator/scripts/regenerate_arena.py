#!/usr/bin/env python3
import os

def generate_sdf():
    # Parameters
    street_width = 0.2  # 20 cm
    street_len = 20.0
    line_width = 0.02   # 2 cm
    line_len = 0.2      # 20 cm segment
    gap_len = 0.2       # 20 cm gap
    
    # Header
    sdf = """<?xml version="1.0" ?>
<!--
  VLM Air Emergency Service Indoor Arena - GENERATED
  Specs: 
  - Street Width: 0.2m
  - Line Width: 0.02m (Dashed)
-->
<sdf version="1.9">
  <world name="vlm_arena">
    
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
    
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>0.0</latitude_deg>
      <longitude_deg>0.0</longitude_deg>
      <elevation>0.0</elevation>
      <heading_deg>0.0</heading_deg>
    </spherical_coordinates>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    
    <light type="point" name="light1">
      <pose>0 0 8 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <attenuation><range>50</range><constant>0.5</constant></attenuation>
    </light>
    
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <material>
            <ambient>0.1 0.1 0.1 1</ambient>
            <diffuse>0.1 0.1 0.1 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""
    
    # Generate Streets
    # Horizontal: y = -6, 0, 6
    h_streets = [("bottom", -6), ("middle", 0), ("top", 6)]
    for name, y in h_streets:
        sdf += f"""
    <model name="street_h_{name}">
      <static>true</static>
      <pose>0 {y} 0.001 0 0 0</pose>
      <link name="link">
        <visual name="road">
          <geometry><box><size>{street_len} {street_width} 0.002</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
"""
        # Generate dashes
        # Range -10 to 10. Start at -9.9 roughly
        # Total segments = 20 / (line + gap) roughly
        # Start X
        curr_x = -street_len/2 + line_len/2
        count = 0
        while curr_x < street_len/2:
            sdf += f"""        <visual name="l{count}"><pose>{curr_x:.2f} 0 0.001 0 0 0</pose><geometry><box><size>{line_len} {line_width} 0.001</size></box></geometry><material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material></visual>\n"""
            curr_x += line_len + gap_len
            count += 1
            
        sdf += """      </link>
    </model>
"""

    # Vertical: x = -6, 0, 6
    v_streets = [("left", -6), ("center", 0), ("right", 6)]
    for name, x in v_streets:
        sdf += f"""
    <model name="street_v_{name}">
      <static>true</static>
      <pose>{x} 0 0.001 0 0 0</pose>
      <link name="link">
        <visual name="road">
          <geometry><box><size>{street_width} {street_len} 0.002</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
"""
        # Generate dashes for vertical
        curr_y = -street_len/2 + line_len/2
        count = 0
        while curr_y < street_len/2:
            sdf += f"""        <visual name="l{count}"><pose>0 {curr_y:.2f} 0.001 0 0 0</pose><geometry><box><size>{line_width} {line_len} 0.001</size></box></geometry><material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material></visual>\n"""
            curr_y += line_len + gap_len
            count += 1
            
        sdf += """      </link>
    </model>
"""

    # Add remaining models (Targets, QRs, Gates) - Copied from original idea but with correct Z/Pos
    # Note: Gates are wider than streets now, which is correct (fly through)
    
    other_models = """
    <!-- LANDING PAD at (-10.5, -6) - Target 4 / Start (matches mission default) -->
    <model name="landing_pad_t4">
      <static>true</static>
      <pose>-10.5 -6 0.005 0 0 1.5708</pose>
      <link name="link">
        <visual name="pad">
          <geometry><box><size>1.2 1.2 0.002</size></box></geometry>
          <material><ambient>0.1 0.1 0.7 1</ambient><diffuse>0.2 0.2 0.8 1</diffuse></material>
        </visual>
        <visual name="h_left">
          <pose>-0.3 0 0.002 0 0 0</pose>
          <geometry><box><size>0.12 0.7 0.001</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
        <visual name="h_right">
          <pose>0.3 0 0.002 0 0 0</pose>
          <geometry><box><size>0.12 0.7 0.001</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
        <visual name="h_mid">
          <pose>0 0 0.002 0 0 0</pose>
          <geometry><box><size>0.7 0.12 0.001</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
        <collision name="col"><geometry><box><size>1.2 1.2 0.01</size></box></geometry></collision>
      </link>
    </model>
    
    <!-- DELIVERY MARKER at (10.5, 6) - Target 1 (matches mission default) -->
    <model name="delivery_marker_t1">
      <static>true</static>
      <pose>10.5 6 0.005 0 0 0</pose>
      <link name="link">
        <visual name="base">
          <geometry><box><size>1.2 1.2 0.002</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>
        <visual name="cross_v">
          <pose>0 0 0.002 0 0 0</pose>
          <geometry><box><size>0.18 0.8 0.001</size></box></geometry>
          <material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
        </visual>
        <visual name="cross_h">
          <pose>0 0 0.002 0 0 0</pose>
          <geometry><box><size>0.8 0.18 0.001</size></box></geometry>
          <material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
        </visual>
      </link>
    </model>
    
    <!-- ELECTRICAL TOWER at (6, 10.5) - Target 2 -->
    <model name="tower_t2">
      <static>true</static>
      <pose>6 10.5 0 0 0 0</pose>
      <link name="link">
        <visual name="leg1"><pose>-0.25 -0.25 1 0 0 0</pose><geometry><box><size>0.08 0.08 2</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
        <visual name="leg2"><pose>0.25 -0.25 1 0 0 0</pose><geometry><box><size>0.08 0.08 2</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
        <visual name="leg3"><pose>-0.25 0.25 1 0 0 0</pose><geometry><box><size>0.08 0.08 2</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
        <visual name="leg4"><pose>0.25 0.25 1 0 0 0</pose><geometry><box><size>0.08 0.08 2</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
        <visual name="beam"><pose>0 0 1.9 0 0 0</pose><geometry><box><size>1 0.08 0.08</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual>
        <visual name="ins1"><pose>-0.35 0 1.7 0 0 0</pose><geometry><cylinder><radius>0.04</radius><length>0.25</length></cylinder></geometry><material><ambient>0.2 0.5 0.2 1</ambient><diffuse>0.3 0.6 0.3 1</diffuse></material></visual>
        <visual name="ins2"><pose>0 0 1.7 0 0 0</pose><geometry><cylinder><radius>0.04</radius><length>0.25</length></cylinder></geometry><material><ambient>0.2 0.5 0.2 1</ambient><diffuse>0.3 0.6 0.3 1</diffuse></material></visual>
        <visual name="ins3"><pose>0.35 0 1.7 0 0 0</pose><geometry><cylinder><radius>0.04</radius><length>0.25</length></cylinder></geometry><material><ambient>0.2 0.5 0.2 1</ambient><diffuse>0.3 0.6 0.3 1</diffuse></material></visual>
        <collision name="col"><pose>0 0 1 0 0 0</pose><geometry><box><size>0.6 0.6 2</size></box></geometry></collision>
      </link>
    </model>
    
    <!-- TALL BUILDING at SE (6, -6) - Target 3 -->
    <model name="building_t3">
      <static>true</static>
      <pose>6 -6 1 0 0 0</pose>
      <link name="link">
        <visual name="body">
          <geometry><box><size>1.5 1.5 2</size></box></geometry>
          <material><ambient>0.5 0.45 0.4 1</ambient><diffuse>0.6 0.55 0.5 1</diffuse></material>
        </visual>
        <visual name="qr_n"><pose>0 0.76 0.5 0 0 0</pose><geometry><box><size>0.2 0.001 0.2</size></box></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
        <visual name="qr_s"><pose>0 -0.76 0.3 0 0 0</pose><geometry><box><size>0.2 0.001 0.2</size></box></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
        <visual name="qr_e"><pose>0.76 0 0.4 0 0 0</pose><geometry><box><size>0.001 0.2 0.2</size></box></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
        <visual name="qr_w"><pose>-0.76 0 0.6 0 0 0</pose><geometry><box><size>0.001 0.2 0.2</size></box></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
        <collision name="col"><geometry><box><size>1.5 1.5 2</size></box></geometry></collision>
      </link>
    </model>
    
    <!-- QR MARKERS -->
"""
    sdf += other_models
    
    # Add QRs (9 grid crossroads + T1 at delivery point)
    qrs = [
        ("sw", -6, -6), ("s", 0, -6), ("se", 6, -6),
        ("w", -6, 0), ("c", 0, 0), ("e", 6, 0),
        ("nw", -6, 6), ("n", 0, 6), ("ne", 6, 6),
        ("t1", 6, 10.5),  # QR at Target 1 (delivery marker) - run generate_qr_codes.py to create qr_t1.png
    ]
    for name, x, y in qrs:
        sdf += f"""
    <model name="qr_{name}">
      <static>true</static>
      <pose>{x} {y} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="qr_surface">
          <geometry><box><size>0.5 0.5 0.002</size></box></geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <pbr><metal><albedo_map>model://qr_marker/textures/qr_{name}.png</albedo_map></metal></pbr>
          </material>
        </visual>
      </link>
    </model>
"""

    # Add Gates
    # Yellow at (-6, -3) and (3, 6)
    # Red at (3, 0) and (6, -3)
    gates = """
    <model name="gate_yellow_1">
      <static>true</static>
      <pose>-6 -3 0.5 0 0 0</pose>
      <link name="link">
        <visual name="left"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="right"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="top"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <collision name="c1"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c2"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c3"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry></collision>
      </link>
    </model>
    
    <model name="gate_red_1">
      <static>true</static>
      <pose>3 0 0.5 0 0 1.5708</pose>
      <link name="link">
        <visual name="left"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <visual name="right"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <visual name="top"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <collision name="c1"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c2"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c3"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry></collision>
      </link>
    </model>

    <model name="gate_yellow_2">
      <static>true</static>
      <pose>3 6 0.5 0 0 1.5708</pose>
      <link name="link">
        <visual name="left"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="right"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <visual name="top"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry><material><ambient>0.9 0.9 0 1</ambient><diffuse>1 1 0 1</diffuse></material></visual>
        <collision name="c1"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c2"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c3"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry></collision>
      </link>
    </model>
    
    <model name="gate_red_2">
      <static>true</static>
      <pose>6 -3 0.5 0 0 3.14159</pose>
      <link name="link">
        <visual name="left"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <visual name="right"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <visual name="top"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry><material><ambient>0.9 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
        <collision name="c1"><pose>-0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c2"><pose>0.7 0 0 0 0 0</pose><geometry><box><size>0.1 0.1 1</size></box></geometry></collision>
        <collision name="c3"><pose>0 0 0.45 0 0 0</pose><geometry><box><size>1.5 0.1 0.1</size></box></geometry></collision>
      </link>
    </model>
"""
    sdf += gates
    sdf += """
  </world>
</sdf>
"""
    
    # Determine correct path relative to this script
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    target_path = os.path.join(pkg_dir, "worlds", "vlm_arena.sdf")
    
    with open(target_path, "w") as f:
        f.write(sdf)
    print("Generated vlm_arena.sdf with corrected specifications.")

if __name__ == "__main__":
    generate_sdf()
