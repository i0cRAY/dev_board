#include <doctest/doctest.h>

#include <nlohmann/json.hpp>

#include <fstream>
#include <string>

#include "core/config.h"

using namespace dev_board;
using nlohmann::json;

namespace {

constexpr const char* kConfigPath = "config/dev_board.json";

json valid() {
    std::ifstream file(kConfigPath);
    REQUIRE(file);
    return json::parse(file, nullptr, true, /*ignore_comments=*/true);
}

std::string error_of(const json& config) {
    try {
        parse_config(config.dump());
    } catch (const ConfigError& error) {
        return error.what();
    }
    return "";
}

bool mentions(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

}  // namespace

TEST_CASE("shipped config matches spec section 11") {
    const Config c = load_config(kConfigPath);
    CHECK(c.grid.cell_size_m == 0.25);
    CHECK(c.zone.width_m == 1.0);
    CHECK(c.zone.ring_width_m == 0.75);
    CHECK(c.zone.width_cells == 4);
    CHECK(c.zone.ring_cells == 3);
    CHECK(c.zone.box_short_side_m == 0.4);
    CHECK(c.evaluate.hole_depth_m == 0.4);
    CHECK(c.evaluate.max_slope_deg == 10.0);
    CHECK(c.evaluate.max_roughness_m == 0.1);
    CHECK(c.evaluate.depth_noise_m == 0.0);
    CHECK(c.evaluate.max_zone_invalid_ratio == 0.1);
    CHECK(c.evaluate.max_cell_invalid_ratio == 0.5);
    CHECK(c.evaluate.min_points_per_cell == 3);
    CHECK(c.evaluate.low_percentile == 0.2);
    CHECK(c.evaluate.refit_rounds == 2);
    CHECK(c.limits.min_distance_m == 0.3);
    CHECK(c.limits.max_tilt_deg == 5.0);
    CHECK(c.suggest.neighbor_rings == 1);
    CHECK(c.suggest.max_distance_m == 8.0);
    CHECK(c.suggest.exclude_radius_m == 2.0);
    CHECK(c.suggest.exclude_expire_ms == 300000);
    CHECK(c.drop_check.drop_max_height_m == 5.0);
    CHECK(c.drop_check.max_speed_mps == 0.3);
    CHECK(c.drop_check.frames == 10);
    CHECK(c.drop_check.min_pass == 8);
    CHECK(c.drop_check.max_wait_ms == 1500);
    CHECK(c.timing.data_max_age_ms == 500);
    CHECK(c.timing.px4_buffer_ms == 1000);
    CHECK(c.timing.interpolation_max_ms == 100);
    CHECK(c.timing.tcp_recv_timeout_ms == 3000);
    CHECK(c.timing.tcp_connect_timeout_ms == 1000);
    CHECK(c.camera.near_m == 0.2);
    CHECK(c.camera.far_m == 20.0);
    CHECK(c.camera.t_cam == std::array<double, 3>{0, 0, 0});
    // 14540 是 server 在用（§4），開發板在 PC 上收 14541
    CHECK(c.network.mavlink_port == 14541);
    // 回放程式送 MAVLink、假 server 送請求的目的地（M2 04 使用者決定 O1）
    CHECK(c.network.board_host == "127.0.0.1");
}

TEST_CASE("depth intrinsics are the RGB intrinsics scaled by 1/4") {
    const Config c = load_config(kConfigPath);
    CHECK(c.camera.depth.width == 160);
    CHECK(c.camera.depth.height == 120);
    CHECK(c.camera.depth.fx == doctest::Approx(c.camera.rgb.fx / 4));
    CHECK(c.camera.depth.fy == doctest::Approx(c.camera.rgb.fy / 4));
    CHECK(c.camera.depth.cx == doctest::Approx(c.camera.rgb.cx / 4));
    CHECK(c.camera.depth.cy == doctest::Approx(c.camera.rgb.cy / 4));
}

TEST_CASE("the ring is the landing offset rounded up to whole cells plus one") {
    json j = valid();
    SUBCASE("0.2 m") {
        j["zone"]["landing_offset_m"] = 0.2;
        const Config c = parse_config(j.dump());
        CHECK(c.zone.ring_width_m == 0.5);
        CHECK(c.zone.ring_cells == 2);
    }
    SUBCASE("0.35 m") {
        j["zone"]["landing_offset_m"] = 0.35;
        const Config c = parse_config(j.dump());
        CHECK(c.zone.ring_width_m == 0.75);
        CHECK(c.zone.ring_cells == 3);
    }
    SUBCASE("0.6 m") {
        j["zone"]["landing_offset_m"] = 0.6;
        const Config c = parse_config(j.dump());
        CHECK(c.zone.ring_width_m == 1.0);
        CHECK(c.zone.ring_cells == 4);
    }
}

TEST_CASE("Zw is rounded up to an even number of cells") {
    json j = valid();
    j["zone"]["width_m"] = 1.2;
    const Config c = parse_config(j.dump());
    CHECK(c.zone.width_m == 1.5);
    CHECK(c.zone.width_cells == 6);
}

TEST_CASE("the old ring width field is rejected") {
    json j = valid();
    j["zone"]["ring_width_m"] = 0.5;
    SUBCASE("beside the landing offset") {
        CHECK(mentions(error_of(j), "zone.ring_width_m"));
    }
    SUBCASE("instead of the landing offset") {
        j["zone"].erase("landing_offset_m");
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
}

TEST_CASE("rounding ignores floating point error but not real excess") {
    CHECK(ceil_cells(1.1, 0.1) == 11);
    CHECK(ceil_cells(0.3, 0.1) == 3);
    CHECK(ceil_cells(0.5, 0.25) == 2);
    CHECK(ceil_cells(0.501, 0.25) == 3);
    CHECK(ceil_cells(0.01, 0.25) == 1);
}

TEST_CASE("bad fields are rejected and named") {
    json j = valid();
    SUBCASE("missing field") {
        j["zone"].erase("width_m");
        CHECK(mentions(error_of(j), "zone.width_m"));
    }
    SUBCASE("missing section") {
        j.erase("zone");
        CHECK(mentions(error_of(j), "zone"));
    }
    SUBCASE("section is not an object") {
        j["zone"] = 3;
        CHECK(mentions(error_of(j), "zone"));
    }
    SUBCASE("misspelled field") {
        j["zone"]["widht_m"] = 1.0;
        CHECK(mentions(error_of(j), "zone.widht_m"));
    }
    SUBCASE("unknown section") {
        j["zoen"] = json::object();
        CHECK(mentions(error_of(j), "zoen"));
    }
    SUBCASE("unknown nested field") {
        j["camera"]["depth"]["hfov"] = 87;
        CHECK(mentions(error_of(j), "camera.depth.hfov"));
    }
    SUBCASE("string for a number") {
        j["zone"]["width_m"] = "1.0";
        CHECK(mentions(error_of(j), "zone.width_m"));
    }
    SUBCASE("bool for a number") {
        j["zone"]["width_m"] = true;
        CHECK(mentions(error_of(j), "zone.width_m"));
    }
    SUBCASE("fraction for an integer") {
        j["drop_check"]["frames"] = 3.7;
        CHECK(mentions(error_of(j), "drop_check.frames"));
    }
    SUBCASE("integer too large for int") {
        j["drop_check"]["frames"] = 18446744073709551615u;
        CHECK(mentions(error_of(j), "drop_check.frames"));
    }
    SUBCASE("zero cell size") {
        j["grid"]["cell_size_m"] = 0;
        CHECK(mentions(error_of(j), "grid.cell_size_m"));
    }
    SUBCASE("zero landing offset") {
        j["zone"]["landing_offset_m"] = 0;
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
    SUBCASE("negative landing offset") {
        j["zone"]["landing_offset_m"] = -0.5;
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
    SUBCASE("ratio above one") {
        j["evaluate"]["max_zone_invalid_ratio"] = 10;
        CHECK(mentions(error_of(j), "evaluate.max_zone_invalid_ratio"));
    }
    SUBCASE("port zero") {
        j["network"]["depth_port"] = 0;
        CHECK(mentions(error_of(j), "network.depth_port"));
    }
    SUBCASE("port too large") {
        j["network"]["depth_port"] = 65536;
        CHECK(mentions(error_of(j), "network.depth_port"));
    }
    SUBCASE("empty host") {
        j["network"]["server_host"] = "";
        CHECK(mentions(error_of(j), "network.server_host"));
    }
    // 開發板程式用 IPv4 位址連線，不查 DNS；啟動時就要擋掉（CODING_STANDARDS A-6，M2 03 review S5）
    SUBCASE("depth host is a name, not an IPv4 address") {
        j["network"]["depth_host"] = "localhost";
        CHECK(mentions(error_of(j), "network.depth_host"));
    }
    SUBCASE("board host is a name, not an IPv4 address") {
        j["network"]["board_host"] = "localhost";
        CHECK(mentions(error_of(j), "network.board_host"));
    }
    SUBCASE("board host missing") {
        j["network"].erase("board_host");
        CHECK(mentions(error_of(j), "network.board_host"));
    }
    SUBCASE("server host has an octet over 255") {
        j["network"]["server_host"] = "192.168.0.256";
        CHECK(mentions(error_of(j), "network.server_host"));
    }
    SUBCASE("t_cam with two values") {
        j["camera"]["t_cam"] = {0, 0};
        CHECK(mentions(error_of(j), "camera.t_cam"));
    }
}

TEST_CASE("contradicting fields are rejected") {
    json j = valid();
    SUBCASE("near not below far") {
        j["camera"]["near_m"] = 20;
        CHECK(mentions(error_of(j), "camera.near_m"));
    }
    SUBCASE("more passes than frames") {
        j["drop_check"]["min_pass"] = 11;
        CHECK(mentions(error_of(j), "drop_check.min_pass"));
    }
    SUBCASE("zone and ring not visible from the drop limit") {
        j["zone"]["landing_offset_m"] = 1.5;  // (0.5 + 1.75) / tan(vfov / 2) = 2.25 / 0.4330 = 5.20 m > 5 m
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
    SUBCASE("zone and ring not visible vertically") {
        j["camera"]["rgb"]["fy"] = 674.4192;  // vfov 約 39°，5 m 高只看得到 ±1.78 m
        j["camera"]["depth"]["fy"] = 168.6048;
        j["zone"]["landing_offset_m"] = 1.25;  // 0.5 + 1.5 = 2.0 m：60° 時 ±2.17 m 放得下，這裡放不下
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
    SUBCASE("zone and ring not visible horizontally") {
        j["camera"]["rgb"]["fx"] = 1011.6288;  // 5 m 高只看得到左右 ±1.58 m
        j["camera"]["depth"]["fx"] = 252.9072;
        j["zone"]["landing_offset_m"] = 1.0;  // 0.5 + 1.25 = 1.75 m
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
    }
    SUBCASE("drop limit too low to see the zone and ring") {
        j["drop_check"]["drop_max_height_m"] = 1.5;
        CHECK(mentions(error_of(j), "zone.landing_offset_m"));
        CHECK(mentions(error_of(j), "zone.width_m"));
        CHECK(mentions(error_of(j), "drop_check.drop_max_height_m"));
        CHECK(mentions(error_of(j), "camera.depth"));
    }
    SUBCASE("far not beyond the suggest limit") {
        j["camera"]["far_m"] = 8.0;
        CHECK(mentions(error_of(j), "camera.far_m"));
    }
    SUBCASE("far not beyond the drop limit") {
        j["suggest"]["max_distance_m"] = 4.0;
        j["camera"]["far_m"] = 5.0;
        CHECK(mentions(error_of(j), "camera.far_m"));
    }
    SUBCASE("near not below the minimum distance") {
        j["camera"]["near_m"] = 0.3;
        CHECK(mentions(error_of(j), "camera.near_m"));
    }
    SUBCASE("minimum distance not below the suggest limit") {
        j["limits"]["min_distance_m"] = 8.0;
        j["drop_check"]["drop_max_height_m"] = 9.0;
        CHECK(mentions(error_of(j), "limits.min_distance_m"));
    }
    SUBCASE("minimum distance not below the drop limit") {
        j["limits"]["min_distance_m"] = 5.0;
        CHECK(mentions(error_of(j), "limits.min_distance_m"));
    }
    SUBCASE("depth fx not scaled") {
        j["camera"]["depth"]["fx"] = 337.2096;
        CHECK(mentions(error_of(j), "camera.depth.fx"));
    }
    SUBCASE("depth fy not scaled") {
        j["camera"]["depth"]["fy"] = 337.2096;
        CHECK(mentions(error_of(j), "camera.depth.fy"));
    }
    SUBCASE("depth cx not scaled") {
        j["camera"]["depth"]["cx"] = 79.0;
        CHECK(mentions(error_of(j), "camera.depth.cx"));
    }
    SUBCASE("depth cy not scaled") {
        j["camera"]["depth"]["cy"] = 59.0;
        CHECK(mentions(error_of(j), "camera.depth.cy"));
    }
    SUBCASE("RGB width not a whole multiple of depth width") {
        j["camera"]["depth"]["width"] = 150;
        CHECK(mentions(error_of(j), "camera.depth.width"));
    }
    SUBCASE("depth height scaled differently from width") {
        j["camera"]["depth"]["height"] = 100;
        CHECK(mentions(error_of(j), "camera.depth.height"));
    }
    SUBCASE("both UDP listeners on one port") {
        j["network"]["command_port"] = j["network"]["mavlink_port"];
        CHECK(mentions(error_of(j), "network.command_port"));
    }
}

TEST_CASE("the widest ring still visible from the drop limit is accepted") {
    json j = valid();
    j["zone"]["landing_offset_m"] = 1.25;  // (0.5 + 1.5) / tan(vfov / 2) = 2.0 / 0.4330 = 4.62 m < 5 m
    CHECK(error_of(j) == "");
}

TEST_CASE("the horizontal view is as wide as the image, not as tall") {
    json j = valid();
    // 寬比高大才測得出來：上下 ±5·240/337.2 = ±3.56 m，左右 ±5·320/505.8 = ±3.16 m。
    // 誤用 height / fx 會只剩 ±5·240/505.8 = ±2.37 m
    j["camera"]["rgb"]["fy"] = 337.2096;
    j["camera"]["depth"]["fy"] = 84.3024;
    j["camera"]["rgb"]["fx"] = 505.8144;
    j["camera"]["depth"]["fx"] = 126.4536;
    j["zone"]["landing_offset_m"] = 2.0;  // 0.5 + 2.25 = 2.75 m
    CHECK(error_of(j) == "");
}

TEST_CASE("depth may be 320x240 (spec section 10)") {
    json j = valid();
    j["camera"]["depth"] = {{"width", 320}, {"height", 240}, {"fx", 277.1281},
                            {"fy", 277.1281}, {"cx", 160.0}, {"cy", 120.0}};
    CHECK(error_of(j) == "");
}

TEST_CASE("depth intrinsics may be rounded when copied by hand") {
    json j = valid();
    j["camera"]["depth"]["fx"] = 138.56;  // rgb fx / 4 = 138.5641
    CHECK(error_of(j) == "");
}

TEST_CASE("text that is not a config object is rejected") {
    CHECK_THROWS_AS(parse_config(""), ConfigError);
    CHECK_THROWS_AS(parse_config("{"), ConfigError);
    CHECK_THROWS_AS(parse_config("[]"), ConfigError);
    CHECK_THROWS_AS(parse_config(R"({"grid": {"cell_size_m": 1e999}})"), ConfigError);
}

TEST_CASE("missing file is reported by name") {
    try {
        load_config("no/such/file.json");
        FAIL("expected ConfigError");
    } catch (const ConfigError& error) {
        CHECK(mentions(error.what(), "no/such/file.json"));
    }
}
