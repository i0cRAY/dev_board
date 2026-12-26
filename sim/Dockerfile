# PX4 SITL＋Gazebo Jetty（M3 01）：在 rescue-gz（docs/demo/gazebo/Dockerfile）上編譯官方 PX4，放進 Gazebo 組的模型和場景。
# 只在 PC 上跑模擬用，不是開發板程式。PX4 原始碼不改。建：docker build -t rescue-px4 sim
FROM rescue-gz
ENV DEBIAN_FRONTEND=noninteractive
# PX4 的 Tools/setup/ubuntu.sh 會裝 Gazebo Harmonic，跟 Jetty 混在一起，所以不用它，套件自己列（照它的清單，拿掉 gz-harmonic 和測試工具）
RUN apt-get update && apt-get install -y --no-install-recommends \
      bc build-essential ccache cmake cppzmq-dev file libeigen3-dev libgstreamer-plugins-base1.0-dev libopencv-dev \
      libssl-dev libunwind-dev libxml2-utils ninja-build pkg-config protobuf-compiler python3-dev python3-pip rsync unzip \
      gstreamer1.0-plugins-bad gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly gstreamer1.0-libav \
    && rm -rf /var/lib/apt/lists/*

# 兩個 repo 都固定 commit，不同時間建出來才會一樣
ARG PX4_COMMIT=8fe762a4514b410efb20b5c9d3b86a7601638aaf
ARG RESCUE_COMMIT=5564a3a00ae65cc5b84568ce7749db88e744462d

# 只抓 SITL 用得到的 submodule（跳過 NuttX、其他模擬器和板子專用的）
RUN git init -q /opt/px4 && cd /opt/px4 && git remote add origin https://github.com/PX4/PX4-Autopilot \
    && git fetch -q --depth 1 origin $PX4_COMMIT && git checkout -q FETCH_HEAD \
    && git config -f .gitmodules --get-regexp 'path$' | cut -d' ' -f2 \
       | grep -vE 'nuttx|gazebo-classic|flightgear|jsbsim|modalai|fuzztest|vertiq|mip_sdk|sbgECom' \
       | xargs git submodule update -q --init --recursive --depth 1 --jobs 4 \
    && pip3 install --no-cache-dir --break-system-packages --ignore-installed -r Tools/setup/requirements.txt

# rescue-gz 裡的 /opt/rescue 是建 image 那天的版本，換成固定的 commit，再用 Gazebo 組的 install.sh 放進 PX4
RUN cd /opt/rescue && git fetch -q --depth 1 origin $RESCUE_COMMIT && git checkout -q FETCH_HEAD \
    && PX4_DIR=/opt/px4 bash install.sh

# 限制平行數：16 GB 的筆電全開會記憶體不夠
ARG JOBS=6
RUN cd /opt/px4 && cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default \
    && grep -E '^gz-(transport|sim|sensors)[0-9]*_DIR' build/px4_sitl_default/CMakeCache.txt \
    && ninja -C build/px4_sitl_default -j $JOBS

# Gazebo 組的育樂街碰撞模型沒有法向量，Jetty 的 dartsim 不收、載入就當掉。只補 image 裡這一份，形狀不變（2026-12-26 使用者決定）
COPY add_normals.py /opt/
RUN python3 /opt/add_normals.py /opt/px4/Tools/simulation/gz/models/quake_district/meshes/collision.obj

# 清掉 rescue-gz 設的路徑：PX4 的 gz_env.sh 會接在後面，舊的模型會先被找到
ENV GZ_SIM_RESOURCE_PATH=
WORKDIR /opt/px4
