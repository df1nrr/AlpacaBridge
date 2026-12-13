// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// Allsky camera cloud cover. The image is injected (AllskyFetcher) and the wall clock is
// fixed, so the cases run with no network and decide night or day themselves. Synthetic star fields
// are encoded to JPEG here with stb_image_write, as the camera would serve them.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/allsky/allsky_drivers.h>
#include <alpacacore/vendor/allsky/allsky_image_analysis.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>

#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include "stb_image_write.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace as = alpacacore::vendor::allsky;
using alpacacore::test::require_alpaca_error;
using Catch::Approx;
using SysClock = std::chrono::system_clock;

// 2026-11-24 22:00 UTC: night at the Isartalsternwarte (47.8 N, 11.5 E).
const SysClock::time_point kNight = SysClock::time_point(std::chrono::seconds(1795557600));
// 2026-06-21 11:00 UTC: the sun about 65 degrees up.
const SysClock::time_point kNoon = SysClock::time_point(std::chrono::seconds(1782039600));

// A 640x480 sky (two decoder-reduced to 320x240): background, noise and @p stars point sources.
std::string star_field_jpeg(int stars, int background = 30, unsigned seed = 7, bool moon = false) {
    const int w = 640;
    const int h = 480;
    std::vector<float> img(static_cast<std::size_t>(w) * h);
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, 2.0f);
    for (auto& p : img) p = static_cast<float>(background) + noise(rng);
    std::uniform_real_distribution<double> ang(0.0, 6.2831853), rad(0.0, 1.0);
    for (int s = 0; s < stars; ++s) {
        const double r = 0.33 * h * std::sqrt(rad(rng));
        const double a = ang(rng);
        const int sx = static_cast<int>(0.47 * w + r * std::cos(a));
        const int sy = static_cast<int>(0.50 * h + r * std::sin(a));
        for (int dy = -4; dy <= 4; ++dy) {
            for (int dx = -4; dx <= 4; ++dx) {
                const int x = sx + dx, y = sy + dy;
                if (x < 0 || y < 0 || x >= w || y >= h) continue;
                img[static_cast<std::size_t>(y) * w + x] += 90.0f * std::exp(-(dx * dx + dy * dy) / (2.0f * 1.4f * 1.4f));
            }
        }
    }
    if (moon) {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                if ((x - 380) * (x - 380) + (y - 260) * (y - 260) < 40 * 40) img[static_cast<std::size_t>(y) * w + x] = 255;
    }
    std::vector<unsigned char> gray(img.size());
    for (std::size_t i = 0; i < img.size(); ++i) gray[i] = static_cast<unsigned char>(std::clamp(img[i], 0.0f, 255.0f));
    std::string bytes;
    stbi_write_jpg_to_func(
        [](void* ctx, void* data, int size) { static_cast<std::string*>(ctx)->append(static_cast<char*>(data), size); },
        &bytes, w, h, 1, gray.data(), 95);
    return bytes;
}

// A scripted camera and a settable wall clock.
struct Sky {
    std::mutex m;
    std::string jpeg = star_field_jpeg(150);
    bool camera_fails = false;
    std::atomic<long long> now_s{std::chrono::duration_cast<std::chrono::seconds>(kNight.time_since_epoch()).count()};
    as::AllskyFetcher camera() {
        return [this](const std::string&, std::chrono::milliseconds) {
            std::lock_guard<std::mutex> lock(m);
            if (camera_fails) throw alpacacore::AlpacaException("camera offline", AlpacaError::DriverException);
            return jpeg;
        };
    }
    as::AllskyClock clock() {
        return [this] { return SysClock::time_point(std::chrono::seconds(now_s.load())); };
    }
    void advance(std::chrono::seconds s) { now_s += s.count(); }
    void set(const std::string& j) {
        std::lock_guard<std::mutex> lock(m);
        jpeg = j;
    }
};

as::AllskyCameraConfig camera_config() {
    as::AllskyCameraConfig c;
    c.image_url = "http://allsky.invalid/image.jpg";
    c.latitude = 47.83;
    c.longitude = 11.46;
    c.clear_sky_stars = 120;  // what the counter finds in a 150-star synthetic field
    c.poll_interval = std::chrono::seconds(3600);
    return c;
}

}  // namespace

TEST_CASE("Allsky - star counting on synthetic fields", "[allsky][observingconditions][unit]") {
    const auto clear = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(120)));
    CHECK(clear.stars >= 100);
    CHECK(clear.stars <= 125);
    const auto overcast = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(0, 80)));
    CHECK(overcast.stars <= 3);  // noise alone is not stars
    CHECK(overcast.sky_median == Approx(80.0).margin(3.0));
    const auto moonlit = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(60, 30, 7, true)));
    CHECK(moonlit.saturated > 0.0);
    CHECK(moonlit.stars <= 62);  // the moon and its glare are no stars
    CHECK(as::allsky_cloud_cover(0, 150) == 100.0);
    CHECK(as::allsky_cloud_cover(75, 150) == 50.0);
    CHECK(as::allsky_cloud_cover(400, 150) == 0.0);
    require_alpaca_error([] { (void)as::decode_allsky_jpeg("<html>404</html>"); }, AlpacaError::DriverException);
    const auto whole = star_field_jpeg(50);
    require_alpaca_error([&] { (void)as::decode_allsky_jpeg(whole.substr(0, whole.size() / 2)); },
                         AlpacaError::DriverException);  // caught mid-write: no EOI marker
}

TEST_CASE("Allsky - sun altitude", "[allsky][observingconditions][unit]") {
    CHECK(as::sun_altitude_deg(kNoon, 47.83, 11.46) == Approx(65.5).margin(1.0));
    CHECK(as::sun_altitude_deg(kNight, 47.83, 11.46) < -40.0);
}

TEST_CASE("Allsky ObservingConditions Driver - Defaults and metadata", "[allsky][observingconditions][unit]") {
    Sky sky;
    auto d = as::create_allsky_observingconditions(3, camera_config(), sky.camera(), sky.clock());
    CHECK_FALSE(d->get_connected());
    CHECK(d->get_name() == "Allsky Camera");
    CHECK(d->get_device_number() == 3);
    CHECK(d->get_driver_info() == "AlpacaCore Allsky ObservingConditions Driver");
    CHECK(d->get_driver_version() == alpacacore::kVersion);
    CHECK(d->get_interface_version() == 2);
    CHECK(d->get_unique_id() == "ALLSKY_OC_3");
}

TEST_CASE("Allsky ObservingConditions Driver - cloud cover at night, none by day", "[allsky][observingconditions][unit]") {
    Sky sky;
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    d->set_connected(true);
    CHECK(d->get_cloud_cover() <= 10.0);
    sky.set(star_field_jpeg(0, 70));
    d->refresh();
    CHECK(d->get_cloud_cover() == 100.0);
    CHECK(d->get_time_since_last_update("CloudCover") == Approx(0.0).margin(1.0));
    sky.advance(std::chrono::seconds(90));
    CHECK(d->get_time_since_last_update("") == Approx(90.0).margin(1.0));
    d->refresh();  // the camera serves the same frame again: the reading does not get younger
    CHECK(d->get_time_since_last_update("") == Approx(90.0).margin(1.0));
    sky.now_s = std::chrono::duration_cast<std::chrono::seconds>(kNoon.time_since_epoch()).count();
    d->refresh();
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::ValueNotSet);
    CHECK(d->get_sensor_description("CloudCover").find("120 stars") != std::string::npos);
}

TEST_CASE("Allsky ObservingConditions Driver - connect failures and range checks", "[allsky][observingconditions][unit]") {
    Sky sky;
    sky.camera_fails = true;
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    require_alpaca_error([&] { d->set_connected(true); }, AlpacaError::DriverException);
    CHECK_FALSE(d->get_connected());
    auto no_url_cfg = camera_config();
    no_url_cfg.image_url.clear();
    auto no_url = as::create_allsky_observingconditions(0, no_url_cfg, sky.camera(), sky.clock());
    require_alpaca_error([&] { no_url->set_connected(true); }, AlpacaError::NotConnected);
    // InvalidValue precedes the connection check.
    require_alpaca_error([&] { d->set_average_period(2.0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)d->get_time_since_last_update("Bogus"); }, AlpacaError::InvalidValue);
}

TEST_CASE("Allsky ObservingConditions Driver - state machine and unsupported sensors", "[allsky][observingconditions][unit]") {
    Sky sky;
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::NotConnected);
    CHECK(d->get_device_state().empty());
    d->set_connected(true);
    CHECK_FALSE(d->get_device_state().empty());
    require_alpaca_error([&] { (void)d->get_temperature(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->get_sky_quality(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->get_time_since_last_update("Humidity"); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->action("x", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)d->command_bool("x", false); }, AlpacaError::MethodNotImplemented);
    d->set_connected(false);
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::NotConnected);
}
