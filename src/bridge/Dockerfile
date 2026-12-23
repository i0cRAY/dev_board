# 編譯和執行橋接程式用：在展示用的 rescue-gz（Gazebo Jetty＋Gazebo 組的模型）上加編譯器。
# 先建 rescue-gz（docs/demo/gazebo/README.md），再建：docker build -t rescue-gz-bridge src/bridge
FROM rescue-gz
RUN apt-get update && apt-get install -y --no-install-recommends g++ ninja-build && rm -rf /var/lib/apt/lists/*
