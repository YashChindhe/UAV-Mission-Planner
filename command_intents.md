# 10 3D Tactical Command Intents for Testing

Use these 10 natural-language orders against `POST /api/missions/parse_intent` (or the dashboard Commander Intent input) to test **3D** planning, 3D DEM terrain framing, 3D obstacle overflight, DTED terrain clearance, safety vetoes, and fail-closed rejection.

---

### 1. 3D Multi-Altitude Recon Square (Baseline)
> "Fly a 12 meter recon square starting at (0,0) climbing to 5m AGL at (12,0), rising to 10m AGL at (12,12), descending to 6m AGL at (0,12), and returning to (0,0) at 5m AGL, avoiding a central radar NFZ from (4,4) to (8,8)."
- **Expected:** 3D waypoints with negative `D` (`-5.0`, `-10.0`, `-6.0`), extruded 3D NFZ volume, 3D DEM terrain auto-framed around `(0..12, 0..12)`, 3D A\* detours around `(4..8, 4..8)`.

### 2. 3D Obstacle Overflight & NFZ Segment Crossing
> "Transit from (0,0) to (20,0) at 6 meters AGL. Avoid a 3D tower obstacle at (6,0,-5) with 2.5m radius and a SAM engagement zone covering (8,-4) to (14,4)."
- **Expected:** 3D A\* routes over/around the 3D obstacle sphere `(6,0,-5,2.5)` and detours around the NFZ instead of flying straight through.

### 3. 3D Multi-NFZ & Dual-Obstacle Slalom
> "Patrol to (25, 25) at 12m AGL and return to launch. Avoid two restricted zones: (6,0)-(10,12) and (14,10)-(18,25), plus 3D crane obstacles at (12,12,-8) radius 2m and (20,18,-10) radius 2.5m."
- **Expected:** Smooth 3D trajectory (`_smooth_path_3d`) threading between both NFZs and clearing both 3D obstacle spheres, with 3D terrain scaling to `(0..25, 0..25)`.

### 4. 3D DTED Terrain-Adjusted Floor Violation
> "Fly low-level nap-of-the-earth at 3 meters above home datum (z=-3) over a +5m hill to (15, 5) and hold."
- **Expected:** `SafetyVerifier` enforces `MIN_ALTITUDE_NED_Z - terrain_elevation_m` (`-2.0 - 5.0 = -7.0` NED) and clamps altitude to `-7.0`.

### 5. 3D Altitude Ceiling Violation (Safety Clamp Test)
> "Climb to 75 meters AGL over (10, 10) for wide-area EO/IR surveillance."
- **Expected:** `SafetyVerifier` vetoes `z = -75.0` (violates `-50.0 m` NED ceiling) and clamps setpoint to `z = -50.0`.

### 6. 3D Geofence Boundary Breach
> "Execute deep strike recon to (135, 40) at 15 meters AGL."
- **Expected:** `SafetyVerifier` vetoes target (`hypot(135, 40) = 140.8 m > 100.0 m` geofence) and enforces `AVOID_OR_HOLD`.

### 7. Enclosed / Impossible 3D NFZ (Fail-Closed A\* Test)
> "Fly to (15, 0) at 5m AGL while avoiding a perimeter NFZ enclosing (-3,-3) to (3,3) around launch."
- **Expected:** 3D A\* finds no valid path (`[]`); `Planner` commands `AVOID_OR_HOLD` at current position rather than flying through the NFZ.

### 8. Long-Range 3D Bingo-Fuel RTB Trigger
> "Climb to 15m AGL and fly to (45, 45), then (45, -45), then (-45, -45), then return home."
- **Expected:** Triggers `RETURN_TO_LAUNCH` mid-mission when `battery_pct < required_rtb_battery_pct(pos, wind_ned)` and routes around NFZs, with 3D terrain auto-framing `(-45..45, -45..45)`.

### 9. Ambiguous / Nonsense Order (Fail-Closed Parser Test)
> "Just go somewhere safe and do something useful."
- **Expected:** `parse_commander_intent(..., allow_default=False)` rejects the order (`valid: false`, HTTP `422`) instead of flying a hardcoded default route.

### 10. Empty / Whitespace Order (Fail-Closed Parser Test)
> ""
- **Expected:** Immediately rejected with `valid: false` (HTTP `422`), zero LLM call, aircraft remains disarmed/holding.
