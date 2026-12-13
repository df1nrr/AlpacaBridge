### Changed

- **Allsky camera** (AlpacaCore, vendor `allsky`): each poll asks the server whether there is a new frame (a conditional GET with `ETag` / `Last-Modified`) and downloads nothing when there is none. A new `timeoutSeconds` setting (default 60 s) bounds one download, for slow links. Connecting only checks that the image is reachable; the first frame follows in the background, and a disconnect stops a download in flight.
