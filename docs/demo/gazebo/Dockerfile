# 展示用：只跑 Gazebo（不含 PX4），拍九宮格場景的深度和畫面。版本跟 Gazebo 組一樣用 Jetty（rescue-drone-sim README）。
# 建：docker build -t rescue-gz docs/demo/gazebo
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg lsb-release git \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends gz-jetty python3-gz-transport15 python3-gz-msgs12 \
       mesa-utils libegl1 libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*
# x500 的機身（x500_rescue 用 model://x500 引用）和 Gazebo 組的模型、場景
RUN git clone --depth 1 https://github.com/PX4/PX4-gazebo-models /opt/px4-models \
    && git clone --depth 1 https://github.com/ian970319ian-oss/rescue-drone-sim /opt/rescue
ENV GZ_SIM_RESOURCE_PATH=/opt/rescue/models:/opt/px4-models/models:/opt/rescue/worlds
