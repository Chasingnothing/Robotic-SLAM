#!/usr/bin/env python3
import os

models = []

def add_box(name, x, y, z, sx, sy, sz, yaw=0.0, r=0.7, g=0.7, b=0.72):
    models.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="col"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="vis">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
      </link>
    </model>""")

def add_cyl(name, x, y, z, rad, length, r=0.55, g=0.60, b=0.68):
    models.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="col"><geometry><cylinder><radius>{rad:.3f}</radius><length>{length:.3f}</length></cylinder></geometry></collision>
        <visual name="vis">
          <geometry><cylinder><radius>{rad:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
        </visual>
      </link>
    </model>""")

# === Zone A: Start Lobby x in [-10, 16.5], y in [-8, 6] ===
add_box("zoneA_west",  -10.0, -1.0, 1.75, 0.3, 14.3, 3.5)
add_box("zoneA_south",   3.25, -8.0, 1.75, 26.8, 0.3, 3.5)
add_box("zoneA_east",   16.5, -1.0, 1.75, 0.3, 14.3, 3.5)
add_box("zoneA_north_w", 0.5,  6.0, 1.75, 21.3, 0.3, 3.5)  # x: -10.15 .. 11.15 (open 11.15..15.85)
add_box("zoneA_north_e", 16.175, 6.0, 1.75, 0.65, 0.3, 3.5)

# Rich asymmetric 3D features in Zone A (robot path: (0,0)->(5,-2.5)->(10,-3.5)->(13.5,-1)->(13.5,8.2))
add_cyl("zoneA_pillar1", -5.0,  2.5, 1.5, 0.55, 3.0, 0.8, 0.45, 0.3)
add_cyl("zoneA_pillar2", -4.5, -4.0, 1.5, 0.60, 3.0, 0.3, 0.55, 0.8)
add_cyl("zoneA_pillar3",  3.0,  3.2, 1.5, 0.50, 3.0, 0.8, 0.45, 0.3)
add_cyl("zoneA_pillar4",  9.0,  2.8, 1.4, 0.45, 2.8, 0.3, 0.55, 0.8)
add_box("zoneA_block1",  -6.5, -0.5, 1.0, 1.6, 2.8, 2.0, 0.35, 0.45, 0.6, 0.45)
add_box("zoneA_block2",   2.0, -5.8, 0.85, 2.6, 1.4, 1.7, -0.25, 0.65, 0.55, 0.35)
add_box("zoneA_block3",   7.2, -5.6, 1.1, 2.2, 1.5, 2.2, 0.40, 0.45, 0.6, 0.45)
add_box("zoneA_block4",  -1.5,  3.8, 0.75, 1.8, 1.2, 1.5, -0.50, 0.65, 0.55, 0.35)
add_box("zoneA_ledge",   -8.2,  3.5, 1.25, 1.2, 2.5, 2.5, 0.0, 0.5, 0.5, 0.6)

# === Zone B: 105m Featureless Degenerate Corridor x in [11, 116], y in [6.0, 10.4] ===
# West end-cap at x=11.0
add_box("corr_west_cap", 11.0,  8.2, 1.75, 0.3, 4.6, 3.5, 0.0, 0.75, 0.75, 0.75)
# South wall: solid from x=15.85 to 116.0
add_box("corr_south",    65.925, 6.0, 1.75, 100.15, 0.3, 3.5, 0.0, 0.75, 0.75, 0.75)
# North wall: solid from x=11.0 to 111.15 (open 111.15..115.85 into Zone C)
add_box("corr_north",    61.075, 10.4, 1.75, 100.15, 0.3, 3.5, 0.0, 0.75, 0.75, 0.75)
# East end-cap at x=116.0
add_box("corr_east_cap", 116.0, 8.2, 1.75, 0.3, 4.6, 3.5, 0.0, 0.75, 0.75, 0.75)
# Corridor ceiling (z=3.55)
add_box("corr_ceiling",  63.5,  8.2, 3.55, 105.3, 4.7, 0.15, 0.0, 0.65, 0.65, 0.68)

# === Zone C: End Hall x in [106, 128], y in [10.4, 26] ===
add_box("zoneC_west",   106.0, 18.2, 1.75, 0.3, 15.9, 3.5)
add_box("zoneC_east",   128.0, 18.2, 1.75, 0.3, 15.9, 3.5)
add_box("zoneC_north",  117.0, 26.0, 1.75, 22.3, 0.3, 3.5)
add_box("zoneC_south_w",108.575, 10.4, 1.75, 5.15, 0.3, 3.5)
add_box("zoneC_south_e",121.925, 10.4, 1.75, 12.15, 0.3, 3.5)

# Rich asymmetric 3D features in Zone C
add_cyl("zoneC_pillar1", 109.0, 15.5, 1.5, 0.55, 3.0, 0.8, 0.45, 0.3)
add_cyl("zoneC_pillar2", 122.5, 14.5, 1.5, 0.60, 3.0, 0.3, 0.55, 0.8)
add_cyl("zoneC_pillar3", 123.0, 22.5, 1.5, 0.55, 3.0, 0.8, 0.45, 0.3)
add_cyl("zoneC_pillar4", 109.5, 22.0, 1.4, 0.50, 2.8, 0.3, 0.55, 0.8)
add_box("zoneC_block1",  116.5, 23.2, 1.0, 2.8, 1.4, 2.0, 0.30, 0.45, 0.6, 0.45)
add_box("zoneC_block2",  124.8, 18.5, 1.2, 1.6, 2.8, 2.4, -0.35, 0.65, 0.55, 0.35)
add_box("zoneC_block3",  118.5, 13.0, 0.8, 2.0, 1.5, 1.6, 0.45, 0.65, 0.55, 0.35)

world_xml = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="degenerate_corridor">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <physics type="ode">
      <real_time_update_rate>1000</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.75 0.82 0.90 1</background>
      <shadows>false</shadows>
    </scene>
{''.join(models)}
  </world>
</sdf>
"""
script_dir = os.path.dirname(os.path.abspath(__file__))
out = os.path.normpath(os.path.join(script_dir, "..", "catkin_ws", "src", "hw3_sim", "worlds", "degenerate_corridor.world"))
with open(out, "w") as f:
    f.write(world_xml)
print(f"Wrote {out} ({len(models)} static models)")
