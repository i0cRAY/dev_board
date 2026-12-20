#!/usr/bin/env python3
"""展示用：把 Gazebo 組的九宮格場景（rescue_lesson3.sdf）改成不用 PX4 就能拍照的 world。

PX4 啟動時會自己載入系統插件、生成無人機；這裡沒有 PX4，所以在 world 裡補上：
  - 系統插件（物理、感測器）：Gazebo 組的 README 說世界檔不能寫插件，那是 PX4 的限制，這裡不經過 PX4
  - 靜止懸停的 x500_rescue（Gazebo 組的機型，朝下的深度和彩色相機），機頭朝世界 +X，跟 PX4 生成時一樣
  - 從後上方看場景的觀察相機，拍簡報的場景圖

用法：make_world.py <rescue_lesson3.sdf> <輸出.sdf> <模型原點離地 m>
"""
import sys

src, dst, body_height_m = sys.argv[1], sys.argv[2], float(sys.argv[3])

extra = f"""
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <include>
      <uri>model://x500_rescue</uri>
      <name>x500_rescue</name>
      <static>true</static>
      <pose>0 0 {body_height_m:.3f} 0 0 0</pose>
    </include>
    <model name="observer_cam">
      <static>true</static>
      <pose>-8 0 10.5 0 0.72 0</pose>
      <link name="link">
        <sensor name="observer" type="camera">
          <always_on>1</always_on>
          <update_rate>5</update_rate>
          <topic>observer/image</topic>
          <camera>
            <horizontal_fov>1.15</horizontal_fov>
            <image><width>960</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>200</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""

text = open(src, encoding="utf-8").read()
if text.count("</world>") != 1:
    sys.exit(f"{src} 不是預期的 world 檔")
open(dst, "w", encoding="utf-8").write(text.replace("</world>", extra + "  </world>"))
