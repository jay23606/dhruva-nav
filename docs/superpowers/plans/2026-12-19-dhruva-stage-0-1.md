# Dhruva Stage 0–1 (Set-up + Tablet Chart Plotter) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A public GPLv3 repo with a Rust engine and a Flutter app that, on an Android tablet and on Linux, shows KAP/BSB, MBTiles and GSHHG base-map charts offline, shows the device's GPS position, lets the user make routes and follow them, records tracks, and runs an anchor alarm that keeps working in the background.

**Architecture:** All logic lives in a Rust engine (`crates/`). The engine draws 256 px Web-Mercator chart tiles as PNG; Flutter (`app/`) shows them with `flutter_map` through a custom tile provider and draws the boat, routes and anchor circle on top. Flutter talks to the engine in-process through `flutter_rust_bridge` v2. Device GPS fixes are pushed from Dart into the engine; the engine decides alarms.

**Tech Stack:** Rust stable (edition 2024), `tiny-skia`, `image`, `png`, `rusqlite` (bundled), `shapefile`, `uuid`, `chrono`, `serde`/`serde_json`, `lru`, `thiserror`; Flutter stable 3.x / Dart 3, `flutter_rust_bridge` 2.x, `flutter_map` 8.x, `latlong2`, `geolocator`, `flutter_foreground_task`, `audioplayers`, `permission_handler`, `file_picker`, `path_provider`.

**Spec:** `docs/superpowers/specs/2026-12-19-dhruva-nav-design.md` (approved 2026-12-19). Read it before starting.

## Global Constraints

- Licence GPLv3: `LICENSE` is the GPLv3 text; every source file starts with `SPDX-License-Identifier: GPL-3.0-or-later`.
- Platforms in this plan: Linux desktop and Android only (min Android API 26, *planner's call*). No Windows/macOS/iOS work.
- Offline: no network access anywhere at runtime in stage 0–1 code.
- Safety logic (anchor alarm, route following, Boat GPS rule) lives in Rust, never in Dart.
- No AI, MCP, `dhruvad`, network client mode, NMEA, Signal K or AIS in this plan. Position enters only through `Engine::push_fix` or the simulator.
- The anchor alarm only uses fixes from a device marked "Boat GPS" (spec 7.2). Arming on a device not marked so is refused.
- Units: distances in nautical miles (`_nm`), speeds in knots (`_kn`), bearings in degrees true 0–360 (`_deg`), anchor radius in metres (`_m`). 1 nm = 1852 m. Earth radius 3440.065 nm.
- Touch targets ≥ 48 dp. Must not look like OpenCPN (spec anti-goal): full-screen chart, no menu bar, no toolbar of small icons.
- Commits are local. Creating the public GitHub repo and pushing need the user's explicit yes at that moment.

## Review Focus

1. **App in the background / screen off while anchored** → alarm still sounds, at alarm volume, even if the phone is on silent. (Task 13: foreground-service test + on-device check.)
2. **GPS stops while the anchor alarm is armed** → "GPS lost" alarm after 30 s, never silence. (Task 9: `gps_lost_after_30s_without_fix`.)
3. **GPS jitter or one wild fix** → no false drag alarm from a single outlier; poor-accuracy fixes don't count. (Task 9: `single_outlier_does_not_alarm`, `poor_accuracy_fixes_ignored`.)
4. **App killed or phone restarted while armed** → on next start the anchor watch is armed again at the same spot and radius. (Task 9: `armed_state_survives_restart`.)
5. **A corrupt or unsupported chart file in a chart folder** → that file is listed as an error, every other chart still loads, no crash. (Task 6: `scan_skips_corrupt_file_and_reports_it`.)

---

### Task 1: Repository and toolchain set-up

**Files:**
- Create: `Cargo.toml` (workspace: `crates/dhruva-core`, `crates/dhruva-charts`, `crates/dhruva-engine`), `crates/*/Cargo.toml`, `crates/*/src/lib.rs`, `LICENSE`, `README.md`, `.gitignore`, `rust-toolchain.toml`, `.github/workflows/rust.yml`
- Already exists: `docs/superpowers/specs/…`, `docs/superpowers/plans/…`

- [ ] **Step 1: Check tools.** Rust, Flutter and the Android SDK are not installed on this machine (checked 2026-12-19). Ask the user to install them (rustup from rustup.rs; Flutter stable; Android Studio with SDK + NDK) or to approve you running the official installers. Verify: `cargo --version`, `flutter doctor` shows Linux and Android toolchains OK.
- [ ] **Step 2: `git init`** in `/home/sunay/code/dhruva-nav`, branch `main`.
- [ ] **Step 3: Write the workspace** with the three empty crates, `rust-toolchain.toml` (stable, targets `aarch64-linux-android`, `armv7-linux-androideabi`, `x86_64-linux-android`), GPLv3 `LICENSE`, README (one paragraph from spec §1, build instructions), `.gitignore` (Rust `target/`, Flutter build dirs).
- [ ] **Step 4: CI** `.github/workflows/rust.yml`: on push/PR, ubuntu-latest, `cargo fmt --check`, `cargo clippy --workspace -- -D warnings`, `cargo test --workspace`.
- [ ] **Step 5: Verify** `cargo test --workspace` → `ok` (0 tests).
- [ ] **Step 6: Commit** `git add -A && git commit -m "Set up Dhruva workspace, licence and CI"`.
- [ ] **Step 7: Ask the user** "Create the public GitHub repo dhruva-nav under your account and push main?" Only on a yes: `gh repo create dhruva-nav --public --source . --push`.

### Task 2: Geodesy and tile maths (`dhruva-core`)

**Files:** Create `crates/dhruva-core/src/{geo.rs,tiles.rs,mode.rs}`; tests inline (`#[cfg(test)]`).

**Interfaces — Produces:**
- `pub struct LatLon { pub lat: f64, pub lon: f64 }` (Copy, Debug, PartialEq, Serialize, Deserialize)
- `pub fn distance_nm(a: LatLon, b: LatLon) -> f64` (great circle)
- `pub fn bearing_deg(a: LatLon, b: LatLon) -> f64` (initial true bearing, 0 ≤ x < 360)
- `pub fn destination(from: LatLon, bearing_deg: f64, dist_nm: f64) -> LatLon`
- `pub fn cross_track_nm(from: LatLon, to: LatLon, pos: LatLon) -> f64` (+ = right of track)
- `pub fn along_track_nm(from: LatLon, to: LatLon, pos: LatLon) -> f64`
- `pub struct Bounds { pub south: f64, pub west: f64, pub north: f64, pub east: f64 }` with `fn intersects(&self, o: &Bounds) -> bool`, `fn contains(&self, p: LatLon) -> bool`; `west > east` means the box crosses 180°.
- `pub struct TileId { pub z: u8, pub x: u32, pub y: u32 }` (XYZ scheme, y down)
- `pub fn tile_bounds(t: TileId) -> Bounds`
- `pub fn lonlat_to_world_px(p: LatLon, z: u8) -> (f64, f64)` and `pub fn world_px_to_lonlat(x: f64, y: f64, z: u8) -> LatLon` (256 px tiles)
- `pub fn zoom_for_scale(scale: u32) -> u8` = `round(log2(559_082_264 / scale))`, clamped 0..=22
- `pub enum ColourMode { Day, Dusk, Night }`
- `pub const M_PER_NM: f64 = 1852.0;`

- [ ] **Step 1: Failing tests**
```rust
#[test] fn one_degree_of_longitude_on_equator() { assert!((distance_nm(ll(0.,0.), ll(0.,1.)) - 60.04).abs() < 0.01); }
#[test] fn bearings() { assert!((bearing_deg(ll(0.,0.), ll(1.,0.)) - 0.).abs() < 1e-9); assert!((bearing_deg(ll(0.,0.), ll(0.,1.)) - 90.).abs() < 1e-9); assert!((bearing_deg(ll(0.,0.), ll(0.,-1.)) - 270.).abs() < 1e-9); }
#[test] fn destination_round_trip() { let d = destination(ll(18.9, 72.8), 45., 10.); assert!((distance_nm(ll(18.9,72.8), d) - 10.).abs() < 1e-6); }
#[test] fn cross_track_sign() { assert!(cross_track_nm(ll(0.,0.), ll(1.,0.), ll(0.5, 0.01)) > 0.); assert!(cross_track_nm(ll(0.,0.), ll(1.,0.), ll(0.5,-0.01)) < 0.); }
#[test] fn zoom0_bounds() { let b = tile_bounds(TileId{z:0,x:0,y:0}); assert!((b.north - 85.0511).abs() < 1e-4 && b.west == -180. && b.east == 180.); }
#[test] fn z1_ne_tile() { let b = tile_bounds(TileId{z:1,x:1,y:0}); assert!(b.south.abs() < 1e-9 && b.west == 0.); }
#[test] fn px_round_trip() { let p = ll(18.9, 72.8); let (x,y) = lonlat_to_world_px(p, 12); let q = world_px_to_lonlat(x,y,12); assert!((p.lat-q.lat).abs()<1e-9 && (p.lon-q.lon).abs()<1e-9); }
#[test] fn antimeridian_intersects() { let a = Bounds{south:-20.,west:170.,north:-10.,east:-170.}; assert!(a.intersects(&Bounds{south:-15.,west:-175.,north:-14.,east:-174.})); assert!(!a.intersects(&Bounds{south:-15.,west:0.,north:-14.,east:1.})); }
#[test] fn scale_to_zoom() { assert_eq!(zoom_for_scale(559_082_264), 0); assert_eq!(zoom_for_scale(17_061), 15); }
```
- [ ] **Step 2: Run** `cargo test -p dhruva-core` → fails (not defined).
- [ ] **Step 3: Implement** the interfaces above (spherical formulas, R = 3440.065 nm).
- [ ] **Step 4: Run** `cargo test -p dhruva-core` → all pass.
- [ ] **Step 5: Commit** "Add geodesy and tile maths".

### Task 3: BSB/KAP raster chart reader (`dhruva-charts`)

**Files:** Create `crates/dhruva-charts/src/{lib.rs,error.rs,source.rs,bsb.rs}`, `crates/dhruva-charts/tests/support/bsb_writer.rs`, `crates/dhruva-charts/tests/bsb.rs`.

**Interfaces — Consumes:** Task 2 types. **Produces:**
- `pub enum ChartError { Io(std::io::Error), Corrupt(String), UnsupportedProjection(String), Unsupported(String) }` (thiserror)
- `pub enum ChartKind { Bsb, MbTiles, Basemap }`
- `pub struct ChartInfo { pub path: PathBuf, pub name: String, pub kind: ChartKind, pub bounds: Bounds, pub scale: u32 }` (`scale` = 1:N; basemap uses `u32::MAX`)
- `pub trait ChartSource: Send + Sync { fn info(&self) -> &ChartInfo; fn render_into(&self, tile: TileId, mode: ColourMode, canvas: &mut tiny_skia::Pixmap) -> Result<(), ChartError>; }` — draws only covered pixels; leaves others untouched.
- `pub struct BsbChart`, `BsbChart::open(path: &Path) -> Result<BsbChart, ChartError>`, `fn latlon_to_pixel(&self, p: LatLon) -> Option<(f64, f64)>`, `fn pixel_rgba(&self, x: u32, y: u32, mode: ColourMode) -> Option<[u8; 4]>`; implements `ChartSource`.

Format notes (reference: OpenCPN `gui/src/chartimg.cpp`, GPL, may be ported):
- Text header of records `TAG/…` (`BSB/` with `NA=` name and `RA=width,height`; `KNP/` with `SC=` scale and `PR=` projection; `RGB/n,r,g,b`; `DAY/`, `DSK/`, `NGT/` palettes; `REF/n,x,y,lat,lon`; `PLY/n,lat,lon`; `WPX/`,`PWX/` polynomials). Header ends with `0x1A`, then one byte = bits per pixel `d` (1–7).
- Each row: row number as a base-128 varint (high bit = more bytes), then runs until a `0x00` byte. Run byte `b`: colour index `(b & mask) >> (7-d)` where `mask = ((1<<d)-1) << (7-d)`; count `b & ((1<<(7-d))-1)`; while the byte has bit 7 set, read the next byte `n` and `count = count*128 + (n & 0x7F)`; pixels in run = `count + 1`.
- File ends with a table of `height+1` big-endian u32 row offsets; the last 4 bytes hold the table's offset. Decode rows lazily via this table, cache decoded rows (LRU, 2048 rows).
- Georeferencing: `PR=MERCATOR` → least-squares affine fit from REF points' `lonlat_to_world_px(_, 0)` to pixel x,y. Other projections → use `WPX`/`PWX` polynomials if present (port `polytrans` from chartimg.cpp), else `UnsupportedProjection`. `bounds` from `PLY` (or REF extent if no PLY). Pixels outside the PLY polygon are not drawn.
- Colour modes: Day → `RGB/` (or `DAY/`), Dusk → `DSK/`, Night → `NGT/`; if a palette is missing, derive it from RGB (Dusk ×0.5, Night: luminance ×0.25 into red channel only).

- [ ] **Step 1: Test-support writer** `write_bsb(path, w, h, depth, palette: &[[u8;3]], pixels: &[u8], refs: &[(f64,f64,f64,f64)], scale: u32)` producing a Mercator KAP (inverse of the decoding above). Used only by tests.
- [ ] **Step 2: Failing tests** in `tests/bsb.rs`:
  - `decodes_pixels_round_trip` — 40×30, depth 3, random indices incl. runs > 127; every `pixel_rgba` equals the palette colour.
  - `mercator_refs_map_corners` — 4 corner REFs; `latlon_to_pixel` of each REF lat/lon within 0.5 px.
  - `dusk_and_night_palettes_used` — file with distinct DSK/NGT entries; `pixel_rgba(_,_,Night)` returns the NGT colour.
  - `truncated_file_is_corrupt_not_panic` — cut the file in half → `Err(ChartError::Corrupt(_))`.
  - `render_into_draws_only_covered_area` — tile half-covered by the chart; covered centre pixel = chart colour, uncovered pixel unchanged (transparent).
  - `real_chart_opens` — `#[ignore]` unless `DHRUVA_TEST_CHARTS` is set; opens every `.kap` under it, asserts non-empty bounds.
- [ ] **Step 3: Run** `cargo test -p dhruva-charts --test bsb` → fails.
- [ ] **Step 4: Implement** `bsb.rs` per the notes.
- [ ] **Step 5: Run** the tests → pass; also `DHRUVA_TEST_CHARTS=~/Documents/Charts/OSM-OpenCPN2-KAP-ArabianSea-20260512-0935 cargo test -p dhruva-charts --test bsb -- --ignored` → pass.
- [ ] **Step 6: Commit** "Add BSB/KAP chart reader".

### Task 4: MBTiles reader

**Files:** Create `crates/dhruva-charts/src/mbtiles.rs`, `crates/dhruva-charts/tests/mbtiles.rs`.

**Produces:** `pub struct MbTilesChart`, `MbTilesChart::open(path: &Path) -> Result<MbTilesChart, ChartError>`; implements `ChartSource`. `bounds` from metadata `bounds` ("w,s,e,n"; whole world if missing); `scale = 559_082_264 >> maxzoom`. Tiles table uses TMS rows: `tile_row = 2^z - 1 - y`. PNG/JPEG/WebP via `image`. A tile above `maxzoom` is drawn by cropping and scaling the nearest lower-zoom parent (overzoom). Raster tiles are not recoloured in Dusk; in Night they are dimmed to 25 % brightness (*planner's call*).

- [ ] **Step 1: Failing tests** (build a temp `.mbtiles` with rusqlite in the test):
  - `reads_tile_with_tms_flip` — insert a red PNG at z=1,x=0,tile_row=1; rendering XYZ tile (1,0,0) gives a red centre pixel.
  - `overzooms_parent_tile` — only z=1 present; rendering a z=3 child draws the matching quarter-of-a-quarter of the parent.
  - `missing_tile_leaves_canvas_untouched`.
  - `not_an_mbtiles_file_is_corrupt` — random bytes → `Err(Corrupt)`.
- [ ] **Step 2: Run** → fails. **Step 3: Implement.** **Step 4: Run** → pass.
- [ ] **Step 5: Commit** "Add MBTiles reader".

### Task 5: GSHHG base map

**Files:** Create `crates/dhruva-charts/src/{basemap.rs,palette.rs}`, `crates/dhruva-charts/tests/basemap.rs`.

**Produces:**
- `palette.rs`: `pub fn sea(mode: ColourMode) -> [u8;4]`, `pub fn land(mode: ColourMode) -> [u8;4]`. Day sea `#D4E8F5` / land `#F2E9CF`; Dusk sea `#5A6E7A` / land `#6E6650`; Night sea `#000000` / land `#1E0A00` (*planner's call*; night stays dark red/black).
- `pub struct Basemap`, `Basemap::open(dir: &Path) -> Result<Basemap, ChartError>` expecting `dir/GSHHS_shp/{c,l,i,h,f}/GSHHS_{c,l,i,h,f}_L1.shp` (missing levels allowed; at least one required). Resolution by zoom: z ≤ 3 → c, ≤ 5 → l, ≤ 7 → i, ≤ 9 → h, else f; fall back to the nearest available. Loads a level lazily on first use; keeps per-polygon bounding boxes and skips polygons not intersecting the tile. Implements `ChartSource` (draws land polygons in `land(mode)`; does not paint sea).

- [ ] **Step 1: Failing tests** (write a tiny shapefile with the `shapefile` crate writer: one square island 10°–11°N, 70°–71°E, at level `c` only):
  - `island_centre_is_land` — z=6 tile containing (10.5, 70.5): pixel at that point = `land(Day)`.
  - `open_sea_untouched` — tile far from the island: canvas unchanged.
  - `night_colours` — same as first with `Night` → `land(Night)`.
  - `empty_dir_is_error` → `Err(Unsupported(_))`.
- [ ] **Step 2–4:** run fail → implement → run pass.
- [ ] **Step 5: Commit** "Add GSHHG base map".

### Task 6: Chart catalog and tile renderer

**Files:** Create `crates/dhruva-charts/src/{catalog.rs,render.rs}`, `crates/dhruva-charts/tests/catalog.rs`.

**Produces:**
- `pub struct Catalog`; `pub struct ScanReport { pub catalog: Catalog, pub errors: Vec<(PathBuf, ChartError)> }`; `Catalog::scan(dirs: &[PathBuf]) -> ScanReport` — recursive; `.kap` → BsbChart, `.mbtiles` → MbTilesChart, a directory containing `GSHHS_shp` → Basemap; other files ignored silently; a file that fails to open goes into `errors`, scanning continues.
- `fn charts(&self) -> Vec<&ChartInfo>`; `fn charts_for(&self, tile: TileId) -> Vec<Arc<dyn ChartSource>>` — intersecting charts, skipping any whose `zoom_for_scale(scale) > tile.z + 4` (too detailed to draw at this zoom), sorted coarse→fine (largest `scale` first).
- `pub struct TileRenderer`, `TileRenderer::new(catalog: Arc<Catalog>) -> Self`, `fn render_png(&self, tile: TileId, mode: ColourMode) -> Result<Arc<Vec<u8>>, ChartError>`: fill `sea(mode)`, draw `charts_for` in order (finer charts on top), encode PNG; LRU cache of 512 `(TileId, ColourMode)` entries.

- [ ] **Step 1: Failing tests:**
  - `scan_skips_corrupt_file_and_reports_it` — dir with one good KAP (Task 3 writer), one truncated KAP, one `.txt`; catalog has 1 chart, `errors.len() == 1`, the `.txt` is not an error.
  - `finer_chart_drawn_on_top` — two overlapping KAPs, scale 1:200 000 red and 1:20 000 blue; centre pixel of a z=12 tile inside both = blue.
  - `too_detailed_chart_skipped_at_low_zoom` — a 1:5 000 chart is not in `charts_for` a z=4 tile.
  - `uncovered_tile_is_sea` — no charts; every pixel = `sea(mode)`.
  - `render_is_cached` — two calls return the same `Arc` (`Arc::ptr_eq`).
- [ ] **Step 2–4:** fail → implement → pass.
- [ ] **Step 5: Commit** "Add chart catalog and tile renderer".

### Task 7: Store for waypoints, routes, tracks and settings (`dhruva-engine`)

**Files:** Create `crates/dhruva-engine/src/{lib.rs,error.rs,model.rs,store.rs}`; tests inline.

**Produces:**
- `model.rs`: `Waypoint { id: Uuid, name: String, pos: LatLon }`; `Route { id: Uuid, name: String, points: Vec<Waypoint> }`; `RouteSummary { id: Uuid, name: String, length_nm: f64, points: usize }`; `TrackPoint { pos: LatLon, time: DateTime<Utc> }`; `Track { id: Uuid, name: String, points: Vec<TrackPoint> }`; `TrackSummary { id, name, started: DateTime<Utc>, length_nm: f64 }`. All Serialize/Deserialize/Clone.
- `pub enum EngineError { Store(String), Chart(String), NotFound, NotBoatGps, NoFix }` (thiserror).
- `Store::open(path: &Path) -> Result<Store, EngineError>` (SQLite, schema versioned with `PRAGMA user_version`, WAL mode); `save_waypoint(&Waypoint)`, `list_waypoints() -> Vec<Waypoint>`, `delete_waypoint(Uuid)` (stand-alone marks, not part of a route); `save_route(&Route)`, `get_route(Uuid) -> Result<Route>`, `list_routes() -> Vec<RouteSummary>`, `delete_route(Uuid)`; `start_track(name: &str) -> Uuid`, `append_track_point(Uuid, TrackPoint)`, `get_track(Uuid) -> Result<Track>`, `list_tracks() -> Vec<TrackSummary>`, `delete_track(Uuid)`; `get_setting(key: &str) -> Option<String>`, `set_setting(key: &str, value: &str)`, `delete_setting(key: &str)`.

- [ ] **Step 1: Failing tests:** `waypoint_save_list_delete`, `route_round_trip_keeps_point_order`, `list_routes_reports_length` (two points 1° apart on equator → 60.04 nm ± 0.01), `delete_route_then_get_is_not_found`, `track_points_append_and_read_back_in_order`, `settings_persist_across_reopen` (open, set, drop, reopen, get).
- [ ] **Step 2–4:** fail → implement → pass.
- [ ] **Step 5: Commit** "Add engine store".

### Task 8: Position fixes, simulator and route following

**Files:** Create `crates/dhruva-engine/src/{position.rs,follow.rs}`; tests inline.

**Produces:**
- `PositionFix { pos: LatLon, sog_kn: Option<f64>, cog_deg: Option<f64>, accuracy_m: Option<f64>, time: DateTime<Utc>, source: FixSource }`; `enum FixSource { Device, Simulator }`.
- `SimConfig { start: LatLon, sog_kn: f64, cog_deg: f64 }`; `Simulator::new(cfg: SimConfig, t0: DateTime<Utc>)`; `fn fix_at(&self, t: DateTime<Utc>) -> PositionFix` (dead reckoning along a great circle from `start`, `accuracy_m: Some(5.0)`).
- `FollowStatus { next_index: usize, next_name: String, dtw_nm: f64, btw_deg: f64, xte_nm: f64, eta: Option<DateTime<Utc>>, finished: bool }`.
- `RouteFollower::new(route: Route, arrival_radius_nm: f64)`; `fn update(&mut self, fix: &PositionFix) -> FollowStatus`. Advance to the next waypoint when within `arrival_radius_nm` **or** when `along_track_nm(prev, next, pos)` exceeds the leg length (passed abeam). Before the first waypoint is reached, the leg is from the boat's first fix to waypoint 0. `eta` from `dtw_nm / sog_kn` when `sog_kn > 0.1`. Default arrival radius 0.05 nm.

- [ ] **Step 1: Failing tests:** `simulator_moves_north_at_6kn` (after 10 min at cog 0, 1.0 nm ± 0.001 north), `follower_advances_inside_radius`, `follower_advances_when_passed_abeam` (track 0.2 nm to the side of a waypoint, then beyond it), `follower_finishes_at_last_point`, `xte_sign_matches_side`, `eta_none_when_stopped`.
- [ ] **Step 2–4:** fail → implement → pass.
- [ ] **Step 5: Commit** "Add position, simulator and route following".

### Task 9: Anchor watch

**Files:** Create `crates/dhruva-engine/src/anchor.rs`; tests inline.

**Produces:**
- `AnchorConfig { anchor: LatLon, radius_m: f64 }` (Serialize/Deserialize).
- `enum AnchorState { Disarmed, Watching { distance_m: f64, bearing_deg: f64 }, Dragging { distance_m: f64 }, GpsLost { since: DateTime<Utc> }, PoorAccuracy { accuracy_m: f64 } }`; `fn is_alarm(&self) -> bool` (true for Dragging, GpsLost, PoorAccuracy).
- `AnchorWatch::new()`; `fn arm(&mut self, cfg: AnchorConfig, now: DateTime<Utc>)`; `fn disarm(&mut self)`; `fn config(&self) -> Option<AnchorConfig>`; `fn on_fix(&mut self, fix: &PositionFix) -> AnchorState`; `fn on_tick(&mut self, now: DateTime<Utc>) -> AnchorState`; `fn state(&self) -> AnchorState`.

Rules (constants in the file):
- A fix with `accuracy_m > radius_m / 2` is "poor": it does not count toward drag and does not reset the drag counter.
- `Dragging` when the 3 most recent good fixes are all beyond `radius_m` **and** span ≥ 5 s.
- `Dragging` latches: later fixes back inside the radius do not clear it; only `disarm` or a new `arm` does.
- `GpsLost` when armed and no fix of any quality for 30 s (checked in `on_tick`). Clears to `Watching` on the next good fix.
- `PoorAccuracy` when armed and only poor fixes for 30 s.

- [ ] **Step 1: Failing tests** (radius 50 m): `inside_radius_is_watching`, `single_outlier_does_not_alarm` (one fix 200 m away between good fixes), `three_fixes_outside_over_5s_is_dragging`, `three_fixes_outside_within_2s_is_not_yet_dragging`, `dragging_latches_until_disarm`, `poor_accuracy_fixes_ignored` (fixes 200 m away with accuracy 80 m → not Dragging), `poor_accuracy_for_30s_alarms`, `gps_lost_after_30s_without_fix`, `gps_recovers_on_good_fix`.
- [ ] **Step 2–4:** fail → implement → pass.
- [ ] **Step 5: Commit** "Add anchor watch".

### Task 10: Engine facade and Flutter bridge API

**Files:** Create `crates/dhruva-engine/src/engine.rs`, `crates/dhruva-engine/tests/engine.rs`; Create `app/rust/` (bridge crate `dhruva_bridge`, depends on `dhruva-engine`) with `app/rust/src/api.rs`; add `app/rust` to the workspace.

**Produces (`dhruva-engine`):**
- `EngineConfig { data_dir: PathBuf, chart_dirs: Vec<PathBuf> }`.
- `enum EngineEvent { Fix(PositionFix), Anchor(AnchorState), Follow(Option<FollowStatus>), ChartsChanged }`.
- `Engine::open(cfg: EngineConfig) -> Result<Engine, EngineError>` — opens `data_dir/dhruva.sqlite`, scans chart dirs, restores an armed anchor from setting `anchor` (JSON `AnchorConfig`), starts a 1 s tick thread (anchor `on_tick`, simulator fixes).
- Charts: `render_tile(&self, z: u8, x: u32, y: u32, mode: ColourMode) -> Result<Vec<u8>, EngineError>`; `chart_dirs() -> Vec<PathBuf>`; `set_chart_dirs(Vec<PathBuf>) -> Vec<(PathBuf, String)>` (persists setting `chart_dirs`, rescans, returns errors, emits `ChartsChanged`); `charts() -> Vec<ChartInfo>`.
- Position: `push_fix(&self, fix: PositionFix)`; `set_simulator(&self, cfg: Option<SimConfig>)`; `last_fix() -> Option<PositionFix>`. A fix from the simulator is used exactly like a device fix.
- Boat GPS: `boat_gps(&self) -> Option<bool>` (setting `boat_gps`, `None` until the user answers); `set_boat_gps(&self, v: bool)`.
- Anchor: `arm_anchor(&self, at: Option<LatLon>, radius_m: f64) -> Result<(), EngineError>` — `Err(NotBoatGps)` unless `boat_gps() == Some(true)`; `at = None` uses `last_fix`, `Err(NoFix)` if none; persists setting `anchor`. `disarm_anchor()` deletes it. `anchor_state() -> AnchorState`.
- Waypoints/routes/tracks: pass-throughs to `Store`; `activate_route(id)`, `deactivate_route()`, `follow_status() -> Option<FollowStatus>`; `start_track(name) -> Uuid`, `stop_track()`, `recording_track() -> Option<Uuid>`. While recording, append a point when ≥ 10 m or ≥ 10 s from the last one. Setting `recording_track` persists across restart.
- `subscribe(&self) -> std::sync::mpsc::Receiver<EngineEvent>` (multiple subscribers allowed).

**Produces (bridge):** `app/rust/src/api.rs` mirrors the above as `#[frb(opaque)] pub struct DhruvaEngine` with sync methods, plain DTO structs for every type, and `pub fn events(&self, sink: StreamSink<EngineEventDto>)`. Codegen with `flutter_rust_bridge_codegen generate` into `app/lib/src/rust/`.

- [ ] **Step 1: Failing integration tests** (`tests/engine.rs`, temp dirs):
  - `arm_refused_until_boat_gps` → `Err(NotBoatGps)`; after `set_boat_gps(true)` and a fix → `Ok`.
  - `arm_without_fix_is_no_fix`.
  - `armed_state_survives_restart` — arm, drop engine, `Engine::open` again → `anchor_state()` is `Watching` or `GpsLost`, config equal.
  - `simulator_emits_fixes_and_drags_anchor` — arm at start, simulate 3 kn away; within 40 s of simulated time an `EngineEvent::Anchor(Dragging{..})` arrives. Test hooks: `EngineConfig` gets `#[doc(hidden)] pub clock: Option<Arc<dyn Fn() -> DateTime<Utc> + Send + Sync>>` and `#[doc(hidden)] pub no_tick_thread: bool`; `Engine` gets `#[doc(hidden)] pub fn tick(&self)` that runs one tick synchronously. Tests advance the fake clock 1 s and call `tick()`.
  - `track_records_while_moving` — simulator 5 kn for 60 s → ≥ 5 points.
  - `render_tile_returns_png` — first 8 bytes are the PNG signature.
- [ ] **Step 2–4:** fail → implement → pass (`cargo test --workspace`).
- [ ] **Step 5: Bridge** — write `api.rs`, run codegen, `cargo build -p dhruva_bridge` → OK.
- [ ] **Step 6: Commit** "Add engine facade and Flutter bridge".

### Task 11: Flutter app — chart screen

**Files:** Create `app/` with `flutter create --platforms=linux,android --org org.dhruvanav dhruva_app` (then move into `app/`); `app/lib/main.dart`, `app/lib/engine/engine_api.dart` (abstract `EngineApi` + `BridgeEngineApi`), `app/test/fakes/fake_engine_api.dart`, `app/lib/map/{chart_screen.dart,engine_tile_provider.dart,overlays.dart}`, `app/lib/widgets/instrument_strip.dart`, `app/lib/theme.dart`, `app/lib/gps/device_gps.dart`, `app/test/chart_screen_test.dart`; Create `.github/workflows/flutter.yml`.

**Interfaces — Consumes:** bridge API (Task 10). **Produces:** `abstract class EngineApi` with Dart equivalents of every Task 10 method plus `Stream<EngineEventDto> events()`; `EngineTileProvider(EngineApi api, ColourMode Function() mode)` (a `flutter_map` `TileProvider` whose `ImageProvider` loads `api.renderTile(z,x,y,mode)`); `DhruvaTheme.of(ColourMode) -> ThemeData` (Night: black background, red `#B00000` text, no white anywhere).

Screen (spec: touch-first, not OpenCPN-like): full-screen chart; boat icon rotated to COG; bottom `InstrumentStrip` with SOG and COG as large numerals (≥ 40 sp) and, when following a route, DTW/BTW/XTE; floating buttons (≥ 56 dp): centre-on-boat (toggles follow mode), colour mode cycle (Day→Dusk→Night), menu (Routes, Tracks, Anchor, Settings). `device_gps.dart` streams `geolocator` positions into `api.pushFix` (accuracy → `accuracy_m`, speed m/s → kn).

- [ ] **Step 1: Failing widget tests** with `FakeEngineApi`: `shows_sog_and_cog_from_fix_event` (fix with 6.2 kn / 45° → texts "6.2" and "045°"), `night_mode_uses_red_on_black` (tap mode button twice → scaffold background black), `centre_button_recentres_map_on_fix`.
- [ ] **Step 2: Run** `cd app && flutter test` → fails.
- [ ] **Step 3: Implement** the files above.
- [ ] **Step 4: Run** `flutter test` → pass; `flutter build linux` and `flutter build apk --debug` → succeed.
- [ ] **Step 5: Manual check (Linux):** run with `chart_dirs` set to `~/Documents/Charts`; charts of the Arabian Sea show and pan/zoom smoothly; simulator boat moves.
- [ ] **Step 6: CI** `.github/workflows/flutter.yml`: install Flutter + Rust + Android NDK, `flutter test`, `flutter build linux`, `flutter build apk --debug`.
- [ ] **Step 7: Commit** "Add Flutter chart screen".

### Task 12: Routes and tracks screens

**Files:** Create `app/lib/routes/{routes_screen.dart,route_edit_mode.dart}`, `app/lib/tracks/tracks_screen.dart`, `app/test/routes_test.dart`; Modify `app/lib/map/chart_screen.dart`, `app/lib/map/overlays.dart`.

Behaviour: long-press on the chart drops a mark (stand-alone waypoint) with Rename/Delete/"Go to" (go-to makes a one-point route from the boat and activates it). "New route" puts the chart into edit mode: tap adds a point at the tap position, drag moves a point, tap on a point offers Delete, a large "Done" saves (name defaults to "Route <date>"). Routes list: name, length, points; actions Activate / Edit / Delete (delete asks for confirmation). Active route drawn thick, next waypoint highlighted. Tracks: Start/Stop recording button on the menu; list with name, start, length; show on chart; delete with confirmation.

- [ ] **Step 1: Failing widget tests:** `long_press_drops_mark`, `tapping_chart_in_edit_mode_adds_points` (3 taps → `saveRoute` called with 3 points in order), `activate_route_calls_engine`, `delete_route_asks_first`, `stop_recording_calls_engine`.
- [ ] **Step 2–4:** fail → implement → `flutter test` pass.
- [ ] **Step 5: Commit** "Add routes and tracks screens".

### Task 13: Anchor alarm UI, background service and alarm sound

**Files:** Create `app/lib/anchor/{anchor_sheet.dart,alarm_service.dart}`, `app/assets/sounds/alarm.ogg` (generate a 1 kHz/1.5 kHz alternating tone with `sox`; no third-party audio), `app/test/anchor_test.dart`; Modify `app/android/app/src/main/AndroidManifest.xml` (permissions `ACCESS_FINE_LOCATION`, `ACCESS_BACKGROUND_LOCATION`, `FOREGROUND_SERVICE`, `FOREGROUND_SERVICE_LOCATION`, `POST_NOTIFICATIONS`, `WAKE_LOCK`; service declared with `foregroundServiceType="location"`).

Behaviour:
- Anchor sheet: big "Drop anchor here" button, radius slider 10–300 m (default 40 m), live distance/bearing to anchor, anchor circle on chart. If `boatGps()` is null or false, first ask: "Is this device fixed on the boat? The anchor alarm only uses a device that stays aboard." Yes → `setBoatGps(true)`; No → explain the alarm can't be set from a carried device, and don't arm.
- `AlarmService`: while armed, runs a `flutter_foreground_task` location foreground service (persistent notification "Anchor watch on"), keeps `device_gps` feeding the engine with the screen off. On an alarm state (`isAlarm`), plays `alarm.ogg` looped through `audioplayers` with `AudioContextAndroid(usageType: AndroidUsageType.alarm)` at full volume, shows a full-screen notification, until the user taps "Stop alarm" (which disarms; "Re-arm here" offered).
- On app start, if the engine reports an armed anchor (restored), the service restarts.

- [ ] **Step 1: Failing widget tests:** `asks_boat_gps_question_before_first_arm`, `no_answer_does_not_arm`, `arming_starts_foreground_service` (fake service records `start()`), `dragging_event_starts_alarm_sound` (fake player records `play()`), `restored_armed_anchor_restarts_service`.
- [ ] **Step 2–4:** fail → implement → `flutter test` pass.
- [ ] **Step 5: On-device check (Android tablet), then tell the user the result:** arm with the simulator off and real GPS; lock the screen; walk the tablet 60 m away (or arm with radius 10 m and move it) → alarm sounds with the screen locked and the ringer on silent. Turn on aeroplane mode + disable location → "GPS lost" alarm within ~35 s. Force-stop the app, reopen → anchor still armed.
- [ ] **Step 6: Commit** "Add anchor alarm with background service".

### Task 14: Settings and chart folders

**Files:** Create `app/lib/settings/settings_screen.dart`, `app/test/settings_test.dart`; Modify `AndroidManifest.xml` (`MANAGE_EXTERNAL_STORAGE`, *planner's call*: chart sets are large and Rust reads them by file path, so copying into app storage is not practical).

Behaviour: chart folders list (Add via `file_picker` directory picker; on Android first request "All files access" with an explanation; Remove); after a change shows "N charts loaded" and lists each failed file with its error message. Boat GPS switch with the one-line explanation from Task 13. Simulator switch (start = current map centre, speed and course fields). Colour mode. About: version, GPLv3 notice, "Not for primary navigation" (spec non-goal: not ECDIS).

- [ ] **Step 1: Failing widget tests:** `adding_folder_calls_set_chart_dirs`, `chart_errors_are_listed_by_file`, `boat_gps_switch_updates_engine`, `simulator_switch_starts_simulator_at_map_centre`.
- [ ] **Step 2–4:** fail → implement → `flutter test` pass.
- [ ] **Step 5: Commit** "Add settings and chart folders".

### Task 15: Zepp OS watch project skeleton

**Files:** Create `watch/` via `zeus create dhruva-watch` (Zepp OS API level 3.0+, T-Rex 3 / 480 round as first target), `watch/README.md`.

The watch app is built in stage 5 after the offline watch-link spike (spec 5.3). Here: a skeleton whose one page shows "Dhruva" in ≥ 48 px centred text, so the project, build and licence headers exist.

- [ ] **Step 1:** create the project; add SPDX headers; README states stage 5 and the open risk from spec 5.3.
- [ ] **Step 2: Verify** `cd watch && zeus build` → produces a `.zab` with no errors (if `zeus build` needs a Zepp login, ask the user to run it).
- [ ] **Step 3: Commit** "Add Zepp OS watch skeleton".

---

## Done when

- `cargo test --workspace` and `cd app && flutter test` pass; CI green on Linux and Android builds.
- On an Android tablet: the user's KAP, MBTiles and GSHHG charts show offline in Day/Dusk/Night; GPS position and SOG/COG show; a route can be drawn, activated and followed; a track records; the anchor alarm passes the Task 13 on-device check.
