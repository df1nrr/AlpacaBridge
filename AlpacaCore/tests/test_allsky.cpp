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
#include <condition_variable>
#include <cstdio>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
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

// A 640x480 sky (two decoder-reduced to 320x240): background, noise and @p stars point sources, the stars moved
// @p drift px to the right (the sky's rotation between frames), and @p fixed points that never move (overlay text,
// a logo, hot pixels).
std::string star_field_jpeg(int stars, int background = 30, unsigned seed = 7, bool moon = false, int drift = 0,
                            int fixed = 0) {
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
        const int sx = static_cast<int>(0.47 * w + r * std::cos(a)) + drift;
        const int sy = static_cast<int>(0.50 * h + r * std::sin(a));
        for (int dy = -4; dy <= 4; ++dy) {
            for (int dx = -4; dx <= 4; ++dx) {
                const int x = sx + dx, y = sy + dy;
                if (x < 0 || y < 0 || x >= w || y >= h) continue;
                img[static_cast<std::size_t>(y) * w + x] += 90.0f * std::exp(-(dx * dx + dy * dy) / (2.0f * 1.4f * 1.4f));
            }
        }
    }
    std::mt19937 fixed_rng(99);  // the same places in every frame
    std::uniform_int_distribution<int> fx(static_cast<int>(0.25 * w), static_cast<int>(0.69 * w));
    std::uniform_int_distribution<int> fy(static_cast<int>(0.25 * h), static_cast<int>(0.75 * h));
    for (int f = 0; f < fixed; ++f) {
        const int px = fx(fixed_rng);
        const int py = fy(fixed_rng);
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) img[static_cast<std::size_t>(py + dy) * w + px + dx] = 230.0f;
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

// A scripted camera server and a settable wall clock. Like Apache it answers a conditional request for the
// frame it still serves with 304; with `validators` off it sends none and every request downloads.
struct Sky {
    std::mutex m;
    std::string jpeg = star_field_jpeg(150);
    bool camera_fails = false;
    bool validators = true;
    int frame = 1;                         // bumped by set(): the frame's ETag
    std::vector<as::AllskyRequest> asked;  // every request, probes included
    std::size_t bytes_sent = 0;
    std::atomic<long long> now_s{std::chrono::duration_cast<std::chrono::seconds>(kNight.time_since_epoch()).count()};
    as::AllskyFetcher camera() {
        return [this](const as::AllskyRequest& request) {
            std::lock_guard<std::mutex> lock(m);
            asked.push_back(request);
            if (camera_fails) throw alpacacore::AlpacaException("camera offline", AlpacaError::DriverException);
            as::AllskyImage image;
            if (validators) {
                image.validators.etag = "\"" + std::to_string(frame) + "\"";
                image.validators.last_modified = "Sun, 13 Dec 2026 04:" + std::to_string(10 + frame) + ":00 GMT";
            }
            if (request.probe) return image;
            if (validators && request.held.etag == image.validators.etag) {
                image.not_modified = true;
                return image;
            }
            image.body = jpeg;
            bytes_sent += jpeg.size();
            return image;
        };
    }
    std::size_t downloads() {
        std::lock_guard<std::mutex> lock(m);
        std::size_t n = 0;
        for (const auto& r : asked) n += r.probe ? 0 : 1;
        return n;
    }
    std::size_t bytes() {
        std::lock_guard<std::mutex> lock(m);
        return bytes_sent;
    }
    as::AllskyRequest last() {
        std::lock_guard<std::mutex> lock(m);
        return asked.back();
    }
    as::AllskyClock clock() {
        return [this] { return SysClock::time_point(std::chrono::seconds(now_s.load())); };
    }
    void advance(std::chrono::seconds s) { now_s += s.count(); }
    void set(const std::string& j) {
        std::lock_guard<std::mutex> lock(m);
        jpeg = j;
        ++frame;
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
    d->refresh();
    // One frame alone has no cover: nothing yet tells its stars from what stands still.
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::ValueNotSet);
    sky.advance(std::chrono::minutes(4));
    sky.set(star_field_jpeg(150, 30, 7, false, 4));
    d->refresh();  // four minutes is too little to tell
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::ValueNotSet);
    sky.advance(std::chrono::minutes(1));
    sky.set(star_field_jpeg(150, 30, 7, false, 6));
    d->refresh();
    CHECK(d->get_cloud_cover() <= 10.0);
    sky.set(star_field_jpeg(0, 70));
    d->refresh();
    CHECK(d->get_cloud_cover() == 100.0);
    CHECK(d->get_time_since_last_update("CloudCover") == Approx(0.0).margin(1.0));
    sky.advance(std::chrono::seconds(90));
    CHECK(d->get_time_since_last_update("") == Approx(90.0).margin(1.0));
    d->refresh();  // the camera serves the same frame again (304): the reading does not get younger
    CHECK(d->get_time_since_last_update("") == Approx(90.0).margin(1.0));
    sky.set(star_field_jpeg(0, 70, 8));  // the night sky changed: a new frame, younger reading
    d->refresh();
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
    d->refresh();
    sky.advance(as::kAllskyStaticCompareAge);  // a second frame, the stars drifted: now it has a cloud cover
    sky.set(star_field_jpeg(150, 30, 7, false, 6));
    d->refresh();
    CHECK_FALSE(d->get_device_state().empty());
    require_alpaca_error([&] { (void)d->get_temperature(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->get_sky_quality(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->get_time_since_last_update("Humidity"); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)d->action("x", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)d->command_bool("x", false); }, AlpacaError::MethodNotImplemented);
    d->set_connected(false);
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::NotConnected);
}


TEST_CASE("Allsky ObservingConditions Driver - an unchanged frame is not downloaded again",
          "[allsky][observingconditions][unit]") {
    Sky sky;
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    d->set_connected(true);
    REQUIRE(alpacacore::test::wait_until([&] { return sky.downloads() >= 1; }));
    REQUIRE(alpacacore::test::wait_until([&] { return d->get_time_since_last_update("") >= 0.0; }));
    const std::size_t frame_bytes = sky.bytes();
    CHECK(frame_bytes > 0);
    for (int i = 0; i < 5; ++i) d->refresh();
    CHECK(sky.bytes() == frame_bytes);  // five polls, five 304s, nothing downloaded
    const auto conditional = sky.last();
    CHECK_FALSE(conditional.probe);
    CHECK(conditional.held.etag == "\"1\"");
    CHECK(conditional.held.last_modified == "Sun, 13 Dec 2026 04:11:00 GMT");
    CHECK(conditional.timeout == std::chrono::seconds(60));  // the default download timeout
    sky.advance(as::kAllskyStaticCompareAge);
    sky.set(star_field_jpeg(0, 70));
    d->refresh();
    CHECK(sky.bytes() > frame_bytes);  // a new frame is downloaded
    CHECK(d->get_cloud_cover() == 100.0);
    d->refresh();
    CHECK(sky.last().held.etag == "\"2\"");  // the new frame's validators go out with the next poll
    // A reconnect drops the reading and its validators: the first fetch after it is unconditional.
    d->set_connected(false);
    d->set_connected(true);
    d->refresh();
    CHECK(d->get_time_since_last_update("") >= 0.0);
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::ValueNotSet);  // the history went too
    CHECK(alpacacore::test::wait_until([&] {
        std::lock_guard<std::mutex> lock(sky.m);
        for (std::size_t i = sky.asked.size(); i-- > 0;) {
            if (sky.asked[i].probe) {
                return i + 1 < sky.asked.size() && sky.asked[i + 1].held.empty();
            }
        }
        return false;
    }));
}

TEST_CASE("Allsky ObservingConditions Driver - a server without validators downloads every poll",
          "[allsky][observingconditions][unit]") {
    Sky sky;
    sky.validators = false;
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    d->set_connected(true);
    d->refresh();
    REQUIRE(alpacacore::test::wait_until([&] { return sky.downloads() >= 2; }));  // the poll thread's first fetch and refresh()
    const std::size_t before = sky.downloads();
    sky.advance(std::chrono::seconds(120));
    d->refresh();
    CHECK(sky.downloads() == before + 1);
    CHECK(sky.last().held.empty());
    // The same bytes again are still no new reading: the camera that stopped publishing ages out.
    CHECK(d->get_time_since_last_update("CloudCover") == Approx(120.0).margin(1.0));
    // A 304 to a request that held nothing is the server's error, not "unchanged".
    auto liar = as::create_allsky_observingconditions(
        0, camera_config(),
        [](const as::AllskyRequest& r) {
            as::AllskyImage image;
            image.not_modified = !r.probe;
            return image;
        },
        sky.clock());
    liar->set_connected(true);
    require_alpaca_error([&] { liar->refresh(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)liar->get_cloud_cover(); }, AlpacaError::ValueNotSet);
}

TEST_CASE("Allsky ObservingConditions Driver - connect probes; the first frame follows on the poll thread",
          "[allsky][observingconditions][unit]") {
    Sky sky;
    std::mutex gate_m;
    bool gate_open = false;
    std::condition_variable gate;
    auto slow = [&, inner = sky.camera()](const as::AllskyRequest& r) {
        if (!r.probe) {  // a full frame over a slow link
            std::unique_lock<std::mutex> lock(gate_m);
            gate.wait_for(lock, std::chrono::seconds(10), [&] { return gate_open; });
        }
        return inner(r);
    };
    auto cfg = camera_config();
    cfg.timeout = std::chrono::seconds(180);
    auto d = as::create_allsky_observingconditions(0, cfg, slow, sky.clock());
    d->set_connected(true);  // returns while the frame is still on its way
    CHECK(d->get_connected());
    {
        std::lock_guard<std::mutex> lock(sky.m);
        REQUIRE_FALSE(sky.asked.empty());
        CHECK(sky.asked.front().probe);
        CHECK(sky.asked.front().timeout == std::chrono::seconds(180));
    }
    require_alpaca_error([&] { (void)d->get_cloud_cover(); }, AlpacaError::ValueNotSet);
    CHECK(d->get_time_since_last_update("CloudCover") == -1.0);
    {
        std::lock_guard<std::mutex> lock(gate_m);
        gate_open = true;
    }
    gate.notify_all();
    CHECK(alpacacore::test::wait_until([&] { return d->get_time_since_last_update("") >= 0.0; }));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)d->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("second frame") != std::string::npos);
}

TEST_CASE("Allsky ObservingConditions Driver - a disconnect stops a download in flight",
          "[allsky][observingconditions][unit]") {
    Sky sky;
    std::atomic<bool> saw_cancel{false};
    std::atomic<bool> in_download{false};
    auto stuck = [&, inner = sky.camera()](const as::AllskyRequest& r) {
        if (r.probe) return inner(r);
        in_download = true;
        // A download that would take the whole timeout: it ends only when the driver cancels it.
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(20);
        while (std::chrono::steady_clock::now() < until) {
            if (r.cancelled && r.cancelled()) {
                saw_cancel = true;
                throw alpacacore::AlpacaException("stopped", AlpacaError::NotConnected);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return inner(r);
    };
    auto d = as::create_allsky_observingconditions(0, camera_config(), stuck, sky.clock());
    d->set_connected(true);
    REQUIRE(alpacacore::test::wait_until([&] { return in_download.load(); }));
    const auto t0 = std::chrono::steady_clock::now();
    d->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5));
    CHECK(saw_cancel.load());
    CHECK_FALSE(d->get_connected());
    // The destructor stops one the same way.
    in_download = false;
    saw_cancel = false;
    d->set_connected(true);
    REQUIRE(alpacacore::test::wait_until([&] { return in_download.load(); }));
    const auto t1 = std::chrono::steady_clock::now();
    d.reset();
    CHECK(std::chrono::steady_clock::now() - t1 < std::chrono::seconds(5));
    CHECK(saw_cancel.load());
}

TEST_CASE("Allsky - only stars that moved count", "[allsky][observingconditions][unit]") {
    const std::vector<as::AllskyPoint> before{{10, 10}, {50, 50}, {100, 20}};
    CHECK(as::allsky_moving_stars({{10, 10}, {51, 49}, {104, 20}}, before) == 1);  // within 1 px stands still
    CHECK(as::allsky_moving_stars({{10, 10}, {50, 50}, {100, 20}}, before) == 0);
    CHECK(as::allsky_moving_stars({{13, 10}, {50, 53}}, before) == 2);
    CHECK(as::allsky_moving_stars({{13, 10}}, {}) == 1);
    CHECK(as::allsky_moving_stars({}, before) == 0);
    const auto field = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(60)));
    CHECK(static_cast<int>(field.positions.size()) == field.stars);
    CHECK(field.width == 320);
    CHECK(field.height == 240);
}

TEST_CASE("Allsky ObservingConditions Driver - overlay text and hot pixels are no stars",
          "[allsky][observingconditions][unit]") {
    // An overcast sky with 60 bright points that never move: an overlay in the sky circle. Counted as stars they
    // would read 50 % cloud on a sky that is 100 % cloudy.
    Sky sky;
    sky.set(star_field_jpeg(0, 70, 7, false, 0, 60));
    const auto still = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(0, 70, 7, false, 0, 60)));
    REQUIRE(still.stars >= 50);  // the analysis alone takes them for stars
    auto d = as::create_allsky_observingconditions(0, camera_config(), sky.camera(), sky.clock());
    d->set_connected(true);
    d->refresh();
    sky.advance(as::kAllskyStaticCompareAge);
    sky.set(star_field_jpeg(0, 70, 8, false, 0, 60));  // new noise, the same overlay
    d->refresh();
    CHECK(d->get_cloud_cover() >= 95.0);

    // A clear sky behind the same overlay: the stars that drifted count, the overlay still does not.
    sky.advance(as::kAllskyStaticCompareAge);
    sky.set(star_field_jpeg(150, 30, 7, false, 0, 60));
    d->refresh();
    sky.advance(as::kAllskyStaticCompareAge);
    sky.set(star_field_jpeg(150, 30, 7, false, 6, 60));
    d->refresh();
    CHECK(d->get_cloud_cover() <= 20.0);  // a few real stars fall next to an overlay point
    CHECK(d->get_sensor_description("CloudCover").find("moved") != std::string::npos);
}
