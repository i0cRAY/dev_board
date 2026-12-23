#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include "core/config.h"
#include "core/decision_core.h"
#include "downsample/downsample.h"
#include "link/depth_tcp.h"
#include "program/frame_server.h"
#include "program/stop_signal.h"

// 橋接程式：訂閱 Gazebo 的深度 topic，降採樣後當 TCP server 送給開發板（§4、M6 02）。
// 在跑 Gazebo 的 PC 上執行。姿態和位置不經過這裡，PX4 直接用 MAVLink 送給開發板
namespace {

using Clock = std::chrono::steady_clock;

// Gazebo 組的 x500_rescue、x500_rescue_grip 把深度相機的 topic 設成這個
constexpr const char* kDefaultTopic = "/depth_camera";
// 主迴圈每次最多等這麼久就看有沒有新的一幀：深度最多晚這麼久送出
constexpr std::chrono::milliseconds kPollPeriod{5};
// 每隔這麼久印一次收到的幀數，收不到時看得出來
constexpr std::chrono::seconds kReportPeriod{5};

// gz-transport 在自己的執行緒呼叫 put，主迴圈用 take 拿。只留最新一張（§4 送出端）
class LatestImage {
public:
    void put(const gz::msgs::Image& image) {
        const std::lock_guard<std::mutex> lock(mutex_);
        image_ = image;
    }
    std::optional<gz::msgs::Image> take() {
        const std::lock_guard<std::mutex> lock(mutex_);
        return std::exchange(image_, std::nullopt);
    }

private:
    std::mutex mutex_;
    std::optional<gz::msgs::Image> image_;
};

// Gazebo 的深度影像 → 開發板的深度幀。timestamp 是影像標頭的 sim time（毫秒，§4）。
// 影像不是 R_FLOAT32、資料長度不對時丟 std::runtime_error；縮小倍數不是整數時丟 std::invalid_argument
dev_board::DepthFrame to_depth_frame(const gz::msgs::Image& image, std::uint32_t frame_id,
                                     const dev_board::Config::Camera& camera) {
    if (image.pixel_format_type() != gz::msgs::PixelFormatType::R_FLOAT32) {
        throw std::runtime_error("depth image is not R_FLOAT32");
    }
    const std::size_t pixels = static_cast<std::size_t>(image.width()) * image.height();
    if (image.data().size() != pixels * sizeof(float)) {
        throw std::runtime_error("depth image has " + std::to_string(image.data().size()) + " bytes, expected " +
                                 std::to_string(pixels * sizeof(float)));
    }
    // 複製出來：protobuf 的 bytes 不保證對齊 float
    std::vector<float> depth_m(pixels);
    std::memcpy(depth_m.data(), image.data().data(), image.data().size());

    const auto& stamp = image.header().stamp();
    const auto sim_time = std::chrono::seconds(stamp.sec()) + std::chrono::nanoseconds(stamp.nsec());
    const dev_board::Intrinsics& k = camera.depth;
    return dev_board::DepthFrame{
        frame_id,
        static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(sim_time).count()),
        k.width,
        k.height,
        dev_board::downsample_depth(depth_m.data(),
                                    {static_cast<int>(image.width()), static_cast<int>(image.height())},
                                    {k.width, k.height}, camera.near_m, camera.far_m)};
}

void run(const dev_board::Config& config, const std::string& topic) {
    LatestImage latest;  // 要比 node 晚解構：callback 會用到
    dev_board::program::FrameServer server(config.network.depth_port);
    gz::transport::Node node;
    const std::function<void(const gz::msgs::Image&)> on_image = [&latest](const gz::msgs::Image& image) { latest.put(image); };
    if (!node.Subscribe(topic, on_image)) {
        throw std::runtime_error("cannot subscribe to " + topic);
    }
    std::printf("listening on TCP port %d, depth from Gazebo topic %s\n", config.network.depth_port, topic.c_str());
    std::fflush(stdout);

    std::uint32_t frame_id = 0;
    std::uint32_t reported = 0;
    std::uint64_t sim_time_ms = 0;
    Clock::time_point next_report = Clock::now() + kReportPeriod;
    while (!dev_board::program::stop_requested()) {
        if (const std::optional<gz::msgs::Image> image = latest.take()) {
            const dev_board::DepthFrame frame = to_depth_frame(*image, frame_id, config.camera);
            sim_time_ms = frame.timestamp_ms;
            server.offer(dev_board::link::encode_depth_frame(frame));
            ++frame_id;
        }
        const Clock::time_point now = Clock::now();
        if (now >= next_report) {
            std::printf("%u frames in the last %lld s, sim time %.3f s, board %s\n", frame_id - reported,
                        static_cast<long long>(kReportPeriod.count()), static_cast<double>(sim_time_ms) / 1000.0,
                        server.has_client() ? "connected" : "not connected");
            std::fflush(stdout);
            reported = frame_id;
            next_report = now + kReportPeriod;
        }
        server.serve(now + kPollPeriod);
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) {
        std::fprintf(stderr, "usage: %s <config.json> [Gazebo depth topic, default %s]\n", argv[0], kDefaultTopic);
        return 2;
    }
    try {
        const dev_board::Config config = dev_board::load_config(argv[1]);
        dev_board::program::handle_stop_signals();
        run(config, argc == 3 ? argv[2] : kDefaultTopic);
    } catch (const dev_board::ConfigError& error) {
        std::fprintf(stderr, "config error: %s\n", error.what());
        return 1;
    } catch (const std::exception& error) {
        // 影像格式或大小跟設定檔對不上也走這裡：送錯的深度比停掉更糟
        std::fprintf(stderr, "error: %s\n", error.what());
        return 1;
    }
    return 0;
}
