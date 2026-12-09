# NavProMini SDK (`navpromini_sdk`)

HTTP REST + WebSocket API server (`:8090`) and ROS 2 bridge for the NavProMini AMR.

---

## Network & LAN Cable Usage Guide

All NavProMini services (`navpro-sdk` on `:8090`, `rosbridge` on `:9090`, SSH on `:22`) listen on `0.0.0.0` and work over **Wi-Fi**, **AP Hotspot**, or **Ethernet LAN Cable**:

### Option A — LAN Cable via Router / Switch (DHCP)
1. Plug an Ethernet cable between the robot's LAN port (`eth0`) and your router/switch.
2. The robot automatically acquires a DHCP IP (e.g. `192.168.0.x`) via `Wired connection 1` (`priority 10`, `dhcp-timeout 5s`).
3. Mission Planner auto-discovers the robot across all local Ethernet and Wi-Fi `/24` subnets.

### Option B — Direct LAN Cable (PC ↔ Robot, No Router)
1. Plug an Ethernet cable **directly** between your PC/laptop and the robot's LAN port (`eth0`).
2. After the 5-second DHCP timeout, NetworkManager automatically activates `navpro-eth-direct` (`ipv4.method=shared`) on `eth0` at **`10.42.1.1/24`** and assigns your PC a `10.42.1.x` IP automatically.
3. Connect immediately:
   - **Mission Planner GUI:** Auto-discovers `10.42.1.1` (fast-probed first).
   - **REST SDK Base URL:** `http://10.42.1.1:8090/api/v1`
   - **ROSBridge WebSocket:** `ws://10.42.1.1:9090`
   - **SSH:** `ssh navpromini@10.42.1.1`

---

## New & Updated SDK Endpoints (`http://<robot-ip>:8090/api/v1`)

### 1. IMU & Compass Calibration (Confidence-Driven 3-Step Closed-Loop)
- **`GET /api/v1/imu/calibrate`**
  Returns live calibration state (`active`, `step_index`, `stage`, `instruction`, `progress_pct`, `samples_collected`, `residual_error`, `result`, `saved_calibration`).
- **`POST /api/v1/imu/calibrate`**
  Starts standardized 3-step closed-loop calibration (no request body required):
  1. `gyro_bias` — stationary until `quality >= 0.90` & `SEM <= 0.0015 rad/s`
  2. `accel_level` — stationary until `quality >= 0.88` & `SEM <= 0.015 m/s²`
  3. `mag_ellipsoid` — auto-rotates `>= 360°` until `quality >= 0.82` & `rel_err <= 0.07`
- **`POST /api/v1/imu/calibrate/cancel`**
  Cancels an active calibration run and stops robot rotation immediately.

### 2. Map Post-Processing & Direct Grid Editing
- **`POST /api/v1/maps/<name>/postprocess`**
  Runs vacuum-style occupancy grid cleanup (removes isolated LiDAR speckles to free space `254`, closes 1-pixel wall gaps, smooths straight horizontal/vertical walls, preserves unknown `205`), syncs map files, and reloads `/map_server/load_map` if active.
- **`GET /api/v1/maps/<name>/grid`**
  Returns `{name, width, height, resolution, origin, data_b64}` (raw row-major `uint8` PGM bytes, base64-encoded).
- **`PUT /api/v1/maps/<name>/grid`**
  Updates the saved `.pgm` from `{data_b64}` or `{strokes: [{cx, cy, radius, occupied}]}`, syncs files, and reloads Nav2 `map_server` live if active.
- **`POST /api/v1/maps/<name>/rotate`**
  Rotates a saved map in-place (`{"angle_deg": -35}` or `{"direction": "left"|"right"|"flip"}`), transforming the `.pgm`, `.yaml` origin + `north_yaw`, waypoints, dock/standoff poses, zones (and regenerated filter masks), and road network GeoJSON together, then reloads `map_server` and `route_server` if active.

### 3. Compass-Aligned Mapping & Dock/Standoff Synchronization
- **`POST /api/v1/maps`** & **`POST /api/v1/mapping/finish`**
  Captures `/imu/heading` ENU yaw at mapping start, rotates the saved `.pgm`/`.yaml` into the shared compass ENU frame (so all floors share the same orientation), rotates any saved dock pose JSON and recomputes `standoff_x`, `standoff_y`, `standoff_theta`, and runs map post-processing automatically.

### 4. Save Current Location (Waypoint)
- **`POST /api/v1/waypoints/save_current`**
  Body: `{ "name": "pickup_1", "type": "waypoint" }` (optional `type`: `waypoint`, `dock`, `pickup`, `dropoff`, `home`).
  Captures the robot's current `map`-frame pose `(x, y, theta)` and stores it as a named waypoint.

### 5. Persistent 15-Day Error & Fault Logs
- **`GET /api/v1/logs?days=15&severity=all&limit=500`**
  Returns persistent critical/warning logs over the last 15 days (`id`, `ts`, `severity`, `event`, `title`, `description`, `backend_log`, `data`) including localization dislocation, failed navigation, docking faults, sensor timeouts, and low battery alerts. Records older than 15 days are automatically pruned.
- **`DELETE /api/v1/logs`** and **`POST /api/v1/logs/clean`**
  Cleans all stored logs (or pass `older_than_days` query/JSON field to prune logs older than N days) and returns `{cleaned: true, deleted: N}`.

### 6. Fleet Backup, Export/Import ZIP & 4-Digit P2P Cloning
Exports maps, waypoints, keepout/speed zones, road networks/lanes, dock/standoff poses, missions, schedules, and motion speeds — while excluding per-robot network IPs, IMU hardware calibration, and error logs. Cleanly replaces existing shared fleet data with automatic rollback on validation/write failure:
- **`GET /api/v1/fleet/export`**: Downloads a SHA-256 verified `.zip` fleet bundle.
- **`POST /api/v1/fleet/import`**: Imports from raw `.zip` bytes or `{"zip_b64": "..."}`.
- **`POST /api/v1/fleet/master/start`**, **`GET /api/v1/fleet/master/status`**, **`POST /api/v1/fleet/master/stop`**: Starts/monitors/stops a 10-minute 4-digit PIN Master cloning session.
- **`POST /api/v1/fleet/clone/apply`**: Body `{"code": "1234", "master_ip": "<optional>"}` — auto-discovers Master (or connects to `master_ip`), downloads the verified bundle, and clean-replaces the clone robot.

### 7. Compass-Degree Navigation Goals & Dock Updates
Compass bearing degrees use standard clockwise-from-North convention (`0° = North`, `90° = East`, `180° = South`, `270° = West`):
- **`POST /api/v1/navigation/goto_compass`**: Body `{"x": 1.5, "y": 2.0, "theta": 90.0}` — navigates using `theta` in compass degrees (`0..360`).
- **`POST /api/v1/navigation/goto`**: Accepts optional `"use_compass": true` (or `"compass_deg": 90.0`) to interpret `theta` as compass degrees instead of ENU radians.
- **`PUT /api/v1/dock/pose`** & **`POST /api/v1/waypoints`**: Accepts optional `"use_compass": true` (or `"compass_deg"`) to set dock & standoff orientation using compass degrees and recompute standoff directly.
