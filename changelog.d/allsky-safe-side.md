### Changed

- **Allsky camera** (AlpacaCore, vendor `allsky`): only stars that moved count. Each frame is compared with one at least 5 minutes older, and a detection that stands still (overlay text and graphics, a logo, a hot pixel) is not counted as a star. CloudCover has no value until such a frame exists.
- **Conditions safety monitor** (AlpacaCore, vendor `conditions`): with both a cloud device and a weather device reporting CloudCover, the cloudier one decides, so neither can overrule the other toward "clear". The status text names both readings.
