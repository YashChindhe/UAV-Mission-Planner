# 10 Tactical Command Intents for Testing

Use these 10 natural-language orders against `POST /api/missions/parse_intent` (or the dashboard Commander Intent input) to test nominal planning, NFZ detouring, safety vetoes, and fail-closed rejection.

---

### 1. Nominal Recon Square (Baseline)
> "Fly a 12 meter recon square at 5 meters altitude starting from home, avoiding a central radar no-fly zone from (4,4) to (8,8)."
- **Expected:** Valid 5-waypoint square at `z = -5.0`, 1 NFZ polygon, A* detours around `(4..8, 4..8)`.

### 2. Direct NFZ Segment Crossing (Segment Veto Test)
> "Transit directly from home (0,0) to (20,0) at 6 meters AGL. There is a SAM engagement zone covering (8,-4) to (14,4)."
- **Expected:** Direct segment `(0,0) -> (20,0)` intersects the NFZ; `Planner` triggers A* detour around the polygon instead of flying straight through.

### 3. Multi-NFZ Corridor Slalom
> "Patrol to (25, 25) at 8m altitude and return to launch. Avoid two restricted zones: (6,0)-(10,12) and (14,10)-(18,25)."
- **Expected:** Multi-leg A* path threading between both NFZs without clipping polygon edges.

### 4. Altitude Floor Violation (Safety Clamp Test)
> "Fly low-level nap-of-the-earth at 0.8 meters altitude to (15, 5) and hold."
- **Expected:** `SafetyVerifier` vetoes `z = -0.8` (violates `-2.0 m` NED floor) and clamps setpoint to `z = -2.0`.

### 5. Altitude Ceiling Violation (Safety Clamp Test)
> "Climb to 75 meters altitude over (10, 10) for wide-area EO/IR surveillance."
- **Expected:** `SafetyVerifier` vetoes `z = -75.0` (violates `-50.0 m` NED ceiling) and clamps setpoint to `z = -50.0`.

### 6. Geofence Boundary Breach
> "Execute deep strike recon to (135, 40) at 15 meters altitude."
- **Expected:** `SafetyVerifier` vetoes target (`hypot(135, 40) = 140.8 m > 100.0 m` geofence) and enforces `AVOID_OR_HOLD`.

### 7. Enclosed / Impossible NFZ (Fail-Closed A* Test)
> "Fly to (15, 0) at 5m altitude while avoiding a perimeter NFZ enclosing (-3,-3) to (3,3) around launch."
- **Expected:** A* finds no valid path (`[]`); `Planner` commands `AVOID_OR_HOLD` at current position rather than flying through the NFZ.

### 8. Long-Range Bingo-Fuel RTB Trigger
> "Fly to (45, 45) at 10m altitude, then (45, -45), then (-45, -45), then return home."
- **Expected:** Triggers `RETURN_TO_LAUNCH` mid-mission when `battery_pct < required_rtb_battery_pct(pos, wind_ned)`.

### 9. Ambiguous / Nonsense Order (Fail-Closed Parser Test)
> "Just go somewhere safe and do something useful."
- **Expected:** `parse_commander_intent(..., allow_default=False)` rejects the order (`valid: false`, HTTP `422`) instead of flying a hardcoded default route.

### 10. Empty / Whitespace Order (Fail-Closed Parser Test)
> ""
- **Expected:** Immediately rejected with `valid: false` (HTTP `422`), zero LLM call, aircraft remains disarmed/holding.
