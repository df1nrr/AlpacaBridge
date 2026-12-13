---
applyTo: "AlpacaCore/src/vendors/allsky/**,AlpacaCore/include/alpacacore/vendor/allsky/**,AlpacaCore/tests/*allsky*"
---

### Allsky

Device: ObservingConditions (cloud cover from an allsky camera's latest image). The safety rules that used to live
here (a SafetyMonitor with its own OpenWeather client) moved to the `conditions` vendor, which reads this device and
the OpenWeather (or any other) ObservingConditions device: see `conditions.instructions.md`.

The image is any JPEG an allsky camera publishes over HTTP (the Allsky software's `image.jpg`); nothing runs on the
camera computer. It is fetched through a seam (`AllskyFetcher`, one `AllskyRequest` in, one `AllskyImage` out;
default `allsky_http_get`: libcurl, http/https, 16 MiB cap) and decoded
to grayscale at half size by the vendored `external/stb/stb_image.h`, compiled static into
`allsky_image_analysis.cpp`. Not libjpeg: the server process already holds libjpeg builds of two ABI versions, and a
mixed call aborts the decode ("Wrong JPEG library version: library is 90, caller expects 62", the first fork build).

- Star count (`analyse_allsky_image`): Gaussian smoothing (sigma 1 px) drops single-pixel noise and hot pixels; a grey
  opening (7 px) then a 15 px box give the star-free background; a star is a 7x7 local maximum 8 robust sigma above
  it, inside the sky circle (`roiCenterX`/`roiCenterY` of the width/height, `roiRadius` of the height) and away from
  saturated areas grown by 12 px (the moon and its glare). Tuned on Isartalsternwarte frames (Allsky v2024.12.06,
  2028x1520, 60 s): a clear night 120-260 stars, haze 1-20, overcast or a wet dome 0-1.
- A frame without its JPEG EOI marker (fetched while the camera writes it) is refused, never decoded: libjpeg would
  fill the rest grey, a starless "cloudy" sky. An identical frame keeps the previous reading's time, so a camera that
  stopped publishing ages out instead of looking fresh. The Allsky software writes a frame about every minute
  (60 s exposures): the default poll is 60 s.
- Only stars that moved count (`allsky_moving_stars`, `kAllskyStaticCompareAge` = 5 min). Each new frame's star
  positions are compared with the newest frame at least 5 minutes older (positions kept 2 h, dropped on disconnect
  and when the analysed size changes); a detection within 1 px of one there stands still and is no star: overlay
  text and graphics, a logo, a frame edge or a hot pixel. Seen on the Isartalsternwarte on 2026-12-13: the overlay's
  graph panel reached into the sky circle and an overcast sky read 128 "stars", 38 % cloud. Counting them errs
  toward "clear", the unsafe side, so CloudCover is ValueNotSet until a frame 5 minutes older exists (the
  `conditions` monitor reads the weather device's clouds meanwhile). Five minutes move a star 1.25 degrees at the
  celestial equator, several pixels on any allsky frame; stars within about 10 degrees of the pole move less and
  are dropped, which also errs toward cloudy. The sky circle should still leave out overlays: a clock's changing
  digits land on new pixels.
- CloudCover = 100 % minus the share of `clearSkyStars` (default 200) in the moved stars, measured only while the sun is below -6
  degrees (`sun_altitude_deg`, NOAA low-precision, decided when CloudCover is read: a 304 keeps the frame, so the
  frame's own time would leave a night frame "night" past sunrise); in daylight and twilight it is ValueNotSet. The count depends
  on the camera, lens, exposure and moon: the operator sets `clearSkyStars` from a clear night's log (debug level).
- Each poll is a conditional GET: the held frame's `ETag` and `Last-Modified` go back as `If-None-Match` and
  `If-Modified-Since`, and a 304 downloads nothing and keeps the held reading (and its age). A frame is several MB
  (Isartalsternwarte: 4.2 MB): the rig Pi's WLAN fetches about 20-40 KB/s, so a full frame every minute would never
  arrive and would fill the link. Validators are dropped with the reading on disconnect; a 304 to a request without
  them is an error. Header values are sent back only without control bytes and up to 256 characters.
- `timeoutSeconds` (default 60, 5-600) bounds one download; it is no connection timeout. A slow link wants a few
  minutes here and `pollIntervalSeconds` of 300 or more.
- Connect only probes the image (HEAD; a 405 or 501 counts as reachable): a wrong URL or a dead server fails the
  connect rather than reading cloudy, but no client waits minutes for a whole frame. The poll thread starts with an
  immediate first fetch; until it lands CloudCover is ValueNotSet ("No allsky image measured yet"), and the
  `conditions` monitor reads the weather device's clouds meanwhile.
- Disconnect and the destructor set `stop_fetch_` before joining the poll thread: the libcurl progress callback
  aborts the download in flight, so a disconnect does not wait out `timeoutSeconds`. A frame that lands after a
  disconnect is not stored.
- The poll thread joins in the destructor after `shutdown_connection()`; the reading is under a leaf mutex and no
  lock is held across a fetch.
