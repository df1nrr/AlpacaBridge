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

#pragma once

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/vendor/allsky/allsky_image_analysis.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace alpacacore::vendor::allsky {

/// The validators of the frame already held, sent back so an unchanged frame costs no download.
struct AllskyValidators {
    std::string etag;           ///< the ETag reply header, sent as If-None-Match
    std::string last_modified;  ///< the Last-Modified reply header, sent as If-Modified-Since
    bool empty() const { return etag.empty() && last_modified.empty(); }
};

/// One image request.
struct AllskyRequest {
    std::string url;
    std::chrono::milliseconds timeout{0};
    AllskyValidators held;  ///< empty: no frame held, fetch it whatever it is
    bool probe = false;     ///< only check the image is there (HEAD): no body is fetched
    std::function<bool()> cancelled;  ///< true: stop the request now (the driver is disconnecting); may be empty
};

/// One image reply. The fetcher throws AlpacaException when the request fails or answers 400 and up.
struct AllskyImage {
    bool not_modified = false;  ///< the server answered 304: the held frame is still the latest; body is empty
    std::string body;           ///< the JPEG
    AllskyValidators validators;
};

/// The HTTP seam for the camera image.
using AllskyFetcher = std::function<AllskyImage(const AllskyRequest& request)>;

/// The default fetcher: libcurl, http/https only, 16 MiB cap; a conditional GET when validators are held.
AllskyImage allsky_http_get(const AllskyRequest& request);

/// The clock the night test and the hold-off read (tests pass a fixed one).
using AllskyClock = std::function<std::chrono::system_clock::time_point()>;

struct AllskyCameraConfig {
    std::string image_url;  ///< the latest frame, e.g. https://example.org/allsky/image.jpg
    double latitude = 0.0;
    double longitude = 0.0;
    int clear_sky_stars = 200;  ///< stars a clear night shows: 0 % cloud at or above it
    AllskyRoi roi;
    std::chrono::seconds poll_interval{std::chrono::seconds(60)};  // Allsky writes a frame about every minute
    /// One image download may take this long. A full frame is several MB: a slow link (the rig's WLAN)
    /// needs minutes for it, so this is no connection timeout.
    std::chrono::milliseconds timeout{std::chrono::seconds(60)};
};

/**
 * @brief Cloud cover from an allsky camera (IObservingConditionsV2: CloudCover only).
 *
 * Fetches the latest frame and counts its stars; CloudCover is 100 % minus the share of
 * the clear-sky count. It is only measured while the sun is below -6 degrees: in daylight
 * and twilight CloudCover has no value (ValueNotSet).
 *
 * Each poll is a conditional request: when the server says the frame has not changed (304),
 * nothing is downloaded and the held reading keeps its age. Connecting only checks the image
 * is there (HEAD); the first frame is fetched right after, so CloudCover has no value
 * (ValueNotSet) until it has arrived.
 */
std::unique_ptr<ObservingConditionsDriver> create_allsky_observingconditions(int device_number,
                                                                             const AllskyCameraConfig& config,
                                                                             AllskyFetcher fetcher = {},
                                                                             AllskyClock clock = {});

}  // namespace alpacacore::vendor::allsky
