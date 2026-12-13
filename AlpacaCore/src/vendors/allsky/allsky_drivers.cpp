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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/allsky/allsky_drivers.h>
#include <alpacacore/version.h>
#include <curl/curl.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace alpacacore::vendor::allsky {

namespace {

constexpr const char* kTag = "Allsky";
constexpr std::size_t kMaxImageBytes = std::size_t{16} * 1024 * 1024;

size_t curl_write(char* ptr, size_t size, size_t nmemb, void* userdata) {
    auto* buffer = static_cast<std::string*>(userdata);
    if (buffer == nullptr || size * nmemb > kMaxImageBytes - buffer->size()) return 0;
    buffer->append(ptr, size * nmemb);
    return size * nmemb;
}

std::string normalize_property_name(std::string_view name) {
    std::string out;
    for (char ch : name) {
        if (std::isalnum(static_cast<unsigned char>(ch))) {
            out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
        }
    }
    return out;
}

bool is_ascom_sensor_name(const std::string& n) {
    static const char* const kNames[] = {"cloudcover",     "dewpoint",   "humidity",       "pressure", "rainrate",
                                         "skybrightness",  "skyquality", "skytemperature", "starfwhm", "temperature",
                                         "winddirection", "windgust",   "windspeed"};
    for (const char* k : kNames) {
        if (n == k) return true;
    }
    return false;
}

std::chrono::system_clock::time_point system_now() { return std::chrono::system_clock::now(); }

// A poll thread that runs @p body every @p period until stopped; stop() joins it.
class Poller {
public:
    ~Poller() { stop(); }
    // @p run_now: the first run is right away, not one period on.
    void start(std::chrono::milliseconds period, std::function<void()> body, bool run_now = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_) return;
        running_ = true;
        thread_ = std::thread([this, period, run_now, body = std::move(body)] {
            for (bool wait = !run_now;; wait = true) {
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    if (wait ? cv_.wait_for(lock, period, [this] { return !running_; }) : !running_) return;
                }
                body();
            }
        });
    }
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_) return;
            running_ = false;
        }
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    bool running_ = false;
    std::thread thread_;
};

std::string fmt(double v, const char* f = "%.1f") {
    char buf[32];
    std::snprintf(buf, sizeof(buf), f, v);
    return buf;
}

// The Command members the driver does not support.
#define ALLSKY_NO_COMMANDS                                                                \
    std::string command_blind(std::string_view, bool) override {                          \
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented); \
    }                                                                                     \
    bool command_bool(std::string_view, bool) override {                                  \
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented); \
    }                                                                                     \
    std::string command_string(std::string_view, bool) override {                         \
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented); \
    }

// One camera measurement.
struct CameraReading {
    std::size_t image_hash = 0;  // the frame's bytes: an unchanged frame is not a new reading
    AllskyValidators validators;  // sent with the next request, so an unchanged frame is not downloaded
    AllskyAnalysis analysis;
    int moving = -1;  // stars that moved since a frame kAllskyStaticCompareAge older; -1: no such frame yet
    double cloud_cover = 0.0;  // from `moving`
    std::chrono::system_clock::time_point at{};
};

// The star positions of one earlier frame, kept to tell stars (they drift) from what stands still.
struct FrameStars {
    std::chrono::system_clock::time_point at{};
    int width = 0;
    int height = 0;
    std::vector<AllskyPoint> positions;
};

// How long star positions are kept: a frame is compared with the newest one kAllskyStaticCompareAge older, so this
// only bounds the memory when frames come seldom.
constexpr std::chrono::hours kStarHistory{2};

// Fetches and measures the latest frame. nullopt: the server says the frame behind @p held is still the
// latest (304), so there is nothing new to measure.
std::optional<CameraReading> measure_camera(const AllskyCameraConfig& cfg, const AllskyFetcher& fetcher,
                                            const AllskyClock& clock, const AllskyValidators& held,
                                            std::function<bool()> cancelled) {
    AllskyRequest request;
    request.url = cfg.image_url;
    request.timeout = cfg.timeout;
    request.held = held;
    request.cancelled = std::move(cancelled);
    AllskyImage image = fetcher(request);
    if (image.not_modified) {
        if (held.empty()) {
            throw AlpacaException("Allsky image request answered 304 to an unconditional request",
                                  AlpacaError::DriverException);
        }
        ALPACA_LOG_DEBUG(kTag, "Image unchanged (304): nothing downloaded");
        return std::nullopt;
    }
    const std::string& jpeg = image.body;
    CameraReading r;
    r.validators = std::move(image.validators);
    r.image_hash = std::hash<std::string>{}(jpeg);
    r.analysis = analyse_allsky_image(decode_allsky_jpeg(jpeg), cfg.roi);
    r.at = clock();
    return r;
}

// ---------------------------------------------------------------- ObservingConditions

class AllskyObservingConditionsDriver final : public ObservingConditionsDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    AllskyObservingConditionsDriver(int device_number, AllskyCameraConfig config, AllskyFetcher fetcher,
                                    AllskyClock clock)
        : AsyncConnectable(kTag),
          device_number_(device_number),
          config_(std::move(config)),
          fetcher_(fetcher ? std::move(fetcher) : AllskyFetcher(allsky_http_get)),
          clock_(clock ? std::move(clock) : AllskyClock(system_now)) {}

    ~AllskyObservingConditionsDriver() override {
        stop_fetch_.store(true);  // a download in flight ends now instead of at its timeout
        shutdown_connection();
        poller_.stop();
    }

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "Allsky Camera"; }
    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }
    std::string fallback_unique_id() const override { return "ALLSKY_OC_" + std::to_string(device_number_); }
    std::string get_description() const override { return "Cloud cover from the star count of an allsky camera image"; }
    std::string get_driver_info() const override { return "AlpacaCore Allsky ObservingConditions Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return connected_.load(); }
    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(connected_.load())) return;
        if (connected == connected_.load()) return;
        if (!connected) {
            stop_fetch_.store(true);  // the poll's download in flight ends now: stop() joins it
            poller_.stop();
            connected_.store(false);
            std::lock_guard<std::mutex> lock(mutex_);
            reading_.reset();
            history_.clear();
            return;
        }
        if (config_.image_url.empty()) {
            throw AlpacaException("Allsky: set imageUrl to the camera's latest image", AlpacaError::NotConnected);
        }
        stop_fetch_.store(false);
        // An unreachable image or a wrong URL fails the connect. Only the headers are fetched: a whole frame
        // takes minutes over a slow link, which no client waits for. The first frame follows right away.
        AllskyRequest probe;
        probe.url = config_.image_url;
        probe.timeout = config_.timeout;
        probe.probe = true;
        probe.cancelled = [this] { return stop_fetch_.load(); };
        (void)fetcher_(probe);
        connected_.store(true);
        poller_.start(
            config_.poll_interval,
            [this] {
                try {
                    poll_once();
                } catch (const std::exception& e) {
                    if (!stop_fetch_.load()) ALPACA_LOG_WARN(kTag, std::string("Image poll failed: ") + e.what());
                }
            },
            /*run_now=*/true);
    }

    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view name, std::string_view) override {
        throw AlpacaException("Action not supported: " + std::string(name), AlpacaError::ActionNotImplemented);
    }
    bool can_action(std::string_view) const override { return false; }
    ALLSKY_NO_COMMANDS

    double get_average_period() const override {
        require_connected();
        return 0.0;
    }
    void set_average_period(double period) override {
        if (!std::isfinite(period) || period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: each image is one reading", AlpacaError::InvalidValue);
        }
        require_connected();
    }

    double get_cloud_cover() const override {
        require_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!reading_) throw AlpacaException("No allsky image measured yet", AlpacaError::ValueNotSet);
        if (reading_->moving < 0) {
            throw AlpacaException("Cloud cover needs a second frame 5 minutes after the first: stars move, overlays "
                                  "and hot pixels do not",
                                  AlpacaError::ValueNotSet);
        }
        // Night is decided now, not when the frame came: a 304 keeps the frame, and with it the time it was taken.
        if (sun_altitude_deg(clock_(), config_.latitude, config_.longitude) >= kAllskyNightSunAltitude) {
            throw AlpacaException("Cloud cover is only measured at night (sun below -6 degrees)",
                                  AlpacaError::ValueNotSet);
        }
        return reading_->cloud_cover;
    }
    double get_dew_point() const override { return none("DewPoint"); }
    double get_humidity() const override { return none("Humidity"); }
    double get_pressure() const override { return none("Pressure"); }
    double get_rain_rate() const override { return none("RainRate"); }
    double get_sky_brightness() const override { return none("SkyBrightness"); }
    double get_sky_quality() const override { return none("SkyQuality"); }
    double get_sky_temperature() const override { return none("SkyTemperature"); }
    double get_star_fwhm() const override { return none("StarFWHM"); }
    double get_temperature() const override { return none("Temperature"); }
    double get_wind_direction() const override { return none("WindDirection"); }
    double get_wind_gust() const override { return none("WindGust"); }
    double get_wind_speed() const override { return none("WindSpeed"); }

    double get_time_since_last_update(std::string_view property_name) const override {
        const std::string key = normalize_property_name(property_name);
        if (!key.empty() && !is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        require_connected();
        if (!key.empty() && key != "cloudcover") {
            throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!reading_) return -1.0;
        return std::chrono::duration<double>(clock_() - reading_->at).count();
    }

    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(property_name);
        if (!is_ascom_sensor_name(key)) throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        require_connected();
        if (key != "cloudcover") throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        return "Cloud cover from the allsky image's star count, stars that moved over 5 minutes only (" +
               std::to_string(config_.clear_sky_stars) + " stars = clear); night only";
    }

    void refresh() override {
        require_connected();
        poll_once();
    }

private:
    void require_connected() const {
        if (!connected_.load()) throw AlpacaException("Allsky camera not connected", AlpacaError::NotConnected);
    }
    double none(const char* name) const {
        require_connected();
        throw AlpacaException(std::string(name) + " not implemented: the allsky camera measures cloud cover only",
                              AlpacaError::PropertyNotImplemented);
    }
    // One request for the latest frame, sent with the held frame's validators; throws when it fails.
    void poll_once() {
        AllskyValidators held;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (reading_) held = reading_->validators;
        }
        auto r = measure_camera(config_, fetcher_, clock_, held, [this] { return stop_fetch_.load(); });
        if (r) store(std::move(*r));
    }
    void store(CameraReading r) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_.load()) return;  // a frame that lands after a disconnect is not kept
        // The camera that stops publishing keeps serving its last frame: the same frame again is no new reading,
        // so the reading ages instead of looking fresh.
        if (reading_ && reading_->image_hash == r.image_hash) {
            reading_->validators = std::move(r.validators);
            return;
        }
        // Only what moved since a frame at least kAllskyStaticCompareAge older counts: overlay text, a logo, a frame
        // edge or a hot pixel inside the sky circle would count as stars, which reads the sky clearer than it is.
        const FrameStars* reference = nullptr;
        for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
            if (it->at <= r.at - kAllskyStaticCompareAge && it->width == r.analysis.width &&
                it->height == r.analysis.height) {
                reference = &*it;
                break;
            }
        }
        if (reference != nullptr) {
            r.moving = allsky_moving_stars(r.analysis.positions, reference->positions);
            r.cloud_cover = allsky_cloud_cover(r.moving, config_.clear_sky_stars);
        }
        const bool night = sun_altitude_deg(r.at, config_.latitude, config_.longitude) < kAllskyNightSunAltitude;
        ALPACA_LOG_DEBUG(kTag, "Image: " + std::to_string(r.analysis.stars) + " stars, " +
                                   (r.moving >= 0 ? std::to_string(r.moving) + " moved, cloud " +
                                                        fmt(r.cloud_cover, "%.0f") + " %"
                                                  : std::string("no frame 5 min older to compare yet")) +
                                   ", sky median " + fmt(r.analysis.sky_median) + (night ? ", night" : ", day"));
        history_.push_back(FrameStars{r.at, r.analysis.width, r.analysis.height, r.analysis.positions});
        while (!history_.empty() && history_.front().at < r.at - kStarHistory) history_.pop_front();
        reading_ = std::move(r);
    }

    int device_number_;
    AllskyCameraConfig config_;
    AllskyFetcher fetcher_;
    AllskyClock clock_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> stop_fetch_{false};  // set on disconnect: ends a download in flight
    std::mutex transition_mutex_;
    mutable std::mutex mutex_;  // leaf: the reading only
    std::optional<CameraReading> reading_;
    std::deque<FrameStars> history_;  // under mutex_
    Poller poller_;  // last: joins before the members its body touches go
};

}  // namespace

namespace {

// A header value from the server, safe to send back in a request header: no CR, LF or other control bytes.
std::string header_value(std::string_view v) {
    while (!v.empty() && (v.front() == ' ' || v.front() == '\t')) v.remove_prefix(1);
    while (!v.empty() && std::isspace(static_cast<unsigned char>(v.back()))) v.remove_suffix(1);
    std::string out;
    for (char ch : v) {
        if (static_cast<unsigned char>(ch) >= 0x20 && ch != 0x7F) out.push_back(ch);
    }
    return out.size() <= 256 ? out : std::string();  // an absurd validator is not sent back
}

size_t curl_header(char* ptr, size_t size, size_t nitems, void* userdata) {
    auto* v = static_cast<AllskyValidators*>(userdata);
    const std::string_view line(ptr, size * nitems);
    if (line.substr(0, 5) == "HTTP/") {
        *v = AllskyValidators{};  // a redirect's headers are not the image's
        return size * nitems;
    }
    const auto colon = line.find(':');
    if (colon == std::string_view::npos) return size * nitems;
    const std::string name = normalize_property_name(line.substr(0, colon));
    if (name == "etag") v->etag = header_value(line.substr(colon + 1));
    if (name == "lastmodified") v->last_modified = header_value(line.substr(colon + 1));
    return size * nitems;
}

int curl_progress(void* userdata, curl_off_t, curl_off_t, curl_off_t, curl_off_t) {
    const auto* cancelled = static_cast<const std::function<bool()>*>(userdata);
    return (*cancelled && (*cancelled)()) ? 1 : 0;  // nonzero aborts the transfer
}

}  // namespace

AllskyImage allsky_http_get(const AllskyRequest& request) {
    static std::once_flag init_flag;
    std::call_once(init_flag, [] { curl_global_init(CURL_GLOBAL_DEFAULT); });
    CURL* curl = curl_easy_init();
    if (curl == nullptr) throw AlpacaException("Unable to initialize HTTP client", AlpacaError::DriverException);
    AllskyImage image;
    curl_slist* headers = nullptr;
    if (!request.probe) {
        if (!request.held.etag.empty()) {
            headers = curl_slist_append(headers, ("If-None-Match: " + request.held.etag).c_str());
        }
        if (!request.held.last_modified.empty()) {
            headers = curl_slist_append(headers, ("If-Modified-Since: " + request.held.last_modified).c_str());
        }
    }
    curl_easy_setopt(curl, CURLOPT_URL, request.url.c_str());
    curl_easy_setopt(curl, CURLOPT_PROTOCOLS_STR, "http,https");
    curl_easy_setopt(curl, CURLOPT_REDIR_PROTOCOLS_STR, "http,https");
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(request.timeout.count()));
    curl_easy_setopt(curl, CURLOPT_MAXFILESIZE_LARGE, static_cast<curl_off_t>(kMaxImageBytes));
    curl_easy_setopt(curl, CURLOPT_NOBODY, request.probe ? 1L : 0L);
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curl_write);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &image.body);
    curl_easy_setopt(curl, CURLOPT_HEADERFUNCTION, curl_header);
    curl_easy_setopt(curl, CURLOPT_HEADERDATA, &image.validators);
    curl_easy_setopt(curl, CURLOPT_NOPROGRESS, 0L);
    curl_easy_setopt(curl, CURLOPT_XFERINFOFUNCTION, curl_progress);
    curl_easy_setopt(curl, CURLOPT_XFERINFODATA, &request.cancelled);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "AlpacaBridge-Allsky/1.0");
    const CURLcode result = curl_easy_perform(curl);
    long status = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
    curl_easy_cleanup(curl);
    curl_slist_free_all(headers);
    // Errors never carry the URL.
    if (result == CURLE_ABORTED_BY_CALLBACK) {
        throw AlpacaException("Allsky image request stopped: disconnecting", AlpacaError::NotConnected);
    }
    if (result != CURLE_OK) {
        throw AlpacaException(std::string("Allsky image request failed: ") + curl_easy_strerror(result),
                              AlpacaError::DriverException);
    }
    // A server that does not answer HEAD still serves the image: the probe only asks that it is reachable.
    if (request.probe && (status == 405 || status == 501)) return image;
    if (status >= 400) {
        throw AlpacaException("Allsky image request answered HTTP " + std::to_string(status),
                              AlpacaError::DriverException);
    }
    image.not_modified = (status == 304);
    if (image.not_modified) image.body.clear();
    return image;
}

std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config,
                                                                             AllskyFetcher fetcher, AllskyClock clock) {
    return std::make_unique<AllskyObservingConditionsDriver>(device_number, config, std::move(fetcher),
                                                             std::move(clock));
}

}  // namespace alpacacore::vendor::allsky
