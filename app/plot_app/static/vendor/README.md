# Vendored third-party assets

Local copies of the CSS/JS/fonts the page templates used to load from CDNs, so
Flight Review works with no internet access. Files are unmodified copies of the
URLs below unless noted. To upgrade one, download the new version into a new
versioned folder and update the paths in `plot_app/templates/`.

| Folder | Source |
|---|---|
| `bootswatch-5.3.8/yeti/` | https://cdn.jsdelivr.net/npm/bootswatch@5.3.8/dist/yeti/bootstrap.min.css (*modified*: its Google Fonts `@import` points to `../../google-fonts/open-sans.css`) |
| `bootstrap-5.3.8/js/` | https://cdn.jsdelivr.net/npm/bootstrap@5.3.8/dist/js/bootstrap.bundle.min.js |
| `chosen-1.8.3/` | https://cdnjs.cloudflare.com/ajax/libs/chosen/1.8.3/ (css, jquery js, sprites) |
| `fontawesome-6.5.1/` | https://cdnjs.cloudflare.com/ajax/libs/font-awesome/6.5.1/ (fontawesome + solid css, solid webfonts) |
| `leaflet-1.3.4/` | https://unpkg.com/leaflet@1.3.4/dist/ (css, js, images) |
| `leaflet-omnivore-0.3.1/` | https://api.tiles.mapbox.com/mapbox.js/plugins/leaflet-omnivore/v0.3.1/leaflet-omnivore.min.js |
| `datatables-2.3.4/` | https://cdn.datatables.net/v/bs5/jq-3.7.0/dt-2.3.4/datatables.min.{css,js} and https://cdn.datatables.net/2.3.4/js/dataTables.bootstrap5.js |
| `google-fonts/` | Google Fonts CSS for `Play:400` and `Open Sans` (300/400/700, normal and italic), with the `fonts.gstatic.com` URLs rewritten to the local `.woff2` files |

Map tiles (Mapbox, Esri, Thunderforest) and Cesium imagery are fetched at
runtime and still need internet; offline the map backgrounds are blank.
