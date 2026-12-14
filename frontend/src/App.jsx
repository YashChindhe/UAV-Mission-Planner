import React, { useEffect, useRef, useState } from "react";
import TerrainViewport3D from "./TerrainViewport3D";

const API_BASE = "http://localhost:8000";

const DEFAULT_WAYPOINTS = [
  [0, 0, -5],
  [12, 0, -5],
  [12, 12, -5],
  [0, 12, -5],
  [0, 0, -5],
];

const DEFAULT_NFZS = [[[4, 4], [8, 4], [8, 8], [4, 8]]];

export default function App() {
  const [world, setWorld] = useState(null);
  const [command, setCommand] = useState(null);
  const [simMode, setSimMode] = useState("IDLE");
  const [bingoFuel, setBingoFuel] = useState(15.0);
  const [waypoints, setWaypoints] = useState(DEFAULT_WAYPOINTS);
  const [nfzs, setNfzs] = useState(DEFAULT_NFZS);
  const [orderText, setOrderText] = useState(
    "Recon 12m square, avoid central radar NFZ (4..8, 4..8)"
  );
  const [intentStatus, setIntentStatus] = useState("");
  const [errorMsg, setErrorMsg] = useState("");
  const [trail, setTrail] = useState([[0, 0]]);
  const [logs, setLogs] = useState([]);
  const [faultDuration, setFaultDuration] = useState(1.0);
  const [running, setRunning] = useState(false);
  const [zoom, setZoom] = useState(1.0);
  const [pan, setPan] = useState({ x: 0, y: 0 });
  const [dragStart, setDragStart] = useState(null);
  const [viewMode, setViewMode] = useState("3D");
  const [yawDeg, setYawDeg] = useState(35);
  const [isExpanded, setIsExpanded] = useState(false);

  // Engineering Hyperparameters
  const [params, setParams] = useState({
    geofence_radius_m: 100,
    min_alt_agl_m: 2.0,
    max_alt_agl_m: 50.0,
    bingo_reserve_pct: 15.0,
    arrival_radius_m: 1.5,
    astar_grid_m: 2.0,
    max_heartbeat_ms: 1500,
    lost_link_policy: "RTB",
    wind_n_mps: 0.0,
    wind_e_mps: 0.0,
  });

  useEffect(() => {
    const es = new EventSource(`${API_BASE}/api/stream`);
    es.onmessage = (e) => {
      try {
        const data = JSON.parse(e.data);
        if (data.type === "agent_step") {
          setWorld(data.world);
          setCommand(data.command);
          setSimMode(data.sim_mode ?? "UNKNOWN");
          if (data.bingo_fuel_pct !== undefined) setBingoFuel(data.bingo_fuel_pct);
          const [nx, ny, nz] = data.world.position_ned;
          setTrail((prev) => [...prev.slice(-80), [nx, ny, nz ?? 0]]);
          setLogs((prev) => [...prev.slice(-40), ...(data.reasoning_log ?? [])]);
          if (data.command?.mode === "LAND") setRunning(false);
        } else if (data.type === "fault_injected") {
          setLogs((prev) => [
            ...prev.slice(-40),
            `[FAULT INJECTED] Camera frames dropped for ${data.duration_s}s`,
          ]);
        }
      } catch {
        // Ignore malformed SSE frames
      }
    };
    return () => es.close();
  }, []);

  const parseIntent = async () => {
    setErrorMsg("");
    setIntentStatus("Parsing via Ollama...");
    try {
      const res = await fetch(`${API_BASE}/api/missions/parse_intent`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ order_text: orderText }),
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const data = await res.json();
      const validWps = Array.isArray(data.waypoints_ned)
        ? data.waypoints_ned.filter(
            (w) => Array.isArray(w) && w.length >= 2 && Number.isFinite(Number(w[0])) && Number.isFinite(Number(w[1]))
          ).map((w) => [Number(w[0]), Number(w[1]), Number(w[2] ?? -5)])
        : [];
      const validNfzs = Array.isArray(data.nfz_polygons)
        ? data.nfz_polygons
            .filter((poly) => Array.isArray(poly) && poly.length >= 3)
            .map((poly) =>
              poly
                .filter((p) => Array.isArray(p) && p.length >= 2 && Number.isFinite(Number(p[0])) && Number.isFinite(Number(p[1])))
                .map((p) => [Number(p[0]), Number(p[1])])
            )
            .filter((poly) => poly.length >= 3)
        : [];

      if (validWps.length > 0) setWaypoints(validWps);
      setNfzs(validNfzs);
      setIntentStatus(
        `${data.used_llm ? "Ollama LLM" : "Deterministic Fallback"}: ${data.summary ?? ""}`
      );
    } catch (err) {
      setIntentStatus("");
      setErrorMsg(`Parse Intent failed (is FastAPI running on :8000?): ${err.message}`);
    }
  };

  const startMission = async () => {
    setErrorMsg("");
    setLogs([]);
    setTrail([[0, 0]]);
    setRunning(true);
    try {
      const res = await fetch(`${API_BASE}/api/missions/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          scenario_id: "tactical_nfz",
          waypoints_ned: waypoints,
          nfz_polygons: nfzs,
          geofence_radius_m: params.geofence_radius_m,
          min_alt_agl_m: params.min_alt_agl_m,
          bingo_reserve_pct: params.bingo_reserve_pct,
          astar_grid_m: params.astar_grid_m,
        }),
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
    } catch (err) {
      setRunning(false);
      setErrorMsg(`Start Mission failed: ${err.message}`);
    }
  };

  const injectFault = async () => {
    setErrorMsg("");
    try {
      await fetch(`${API_BASE}/api/faults/inject`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ duration_s: Number(faultDuration) }),
      });
    } catch (err) {
      setErrorMsg(`Fault injection failed: ${err.message}`);
    }
  };

  // Auto-fit bounding box of all waypoints, NFZs, and trail
  const allPts = [
    ...(waypoints ?? []).map(([n, e]) => [n, e]),
    ...(nfzs ?? []).flat(),
    ...trail,
  ];
  const ns = allPts.map((p) => p[0]);
  const es = allPts.map((p) => p[1]);
  const minN = Math.min(...ns, 0) - 2;
  const maxN = Math.max(...ns, 12) + 2;
  const minE = Math.min(...es, 0) - 2;
  const maxE = Math.max(...es, 12) + 2;
  const span = Math.max(maxN - minN, maxE - minE, 10);
  const scale = (200 / span) * zoom;
  const midN = (minN + maxN) / 2;
  const midE = (minE + maxE) / 2;

  const toSvg = (n, e) => [
    120 + (e - midE) * scale + pan.x,
    120 - (n - midN) * scale + pan.y,
  ];
  const uavPt = world ? toSvg(world.position_ned[0], world.position_ned[1]) : toSvg(0, 0);

  return (
    <div className="min-h-screen p-6 max-w-7xl mx-auto space-y-4">
      <header className="flex flex-wrap items-center justify-between gap-4 border-b border-gray-300 pb-4">
        <div>
          <h1 className="text-2xl font-bold tracking-tight">
            Tactical UAV Mission Planner (GCS / Companion Stack)
          </h1>
          <p className="text-xs text-gray-600">
            Inner-loop flight control runs on PX4 MCU (C++); tactical A* routing, SLM/LLM intent & deterministic safety run on GCS/Companion.
          </p>
        </div>
        <div className="flex items-center gap-2">
          <span className="px-2.5 py-1 rounded text-xs font-semibold bg-gray-100 text-gray-800 border border-gray-300">
            SIM: {simMode}
          </span>
          <span className="px-3 py-1 rounded-full text-xs font-semibold bg-emerald-100/70 text-emerald-900 border border-emerald-300">
            MODE: {world?.current_mode ?? "IDLE"}
          </span>
          <button
            onClick={startMission}
            disabled={running}
            className="px-4 py-2 bg-sky-100/80 hover:bg-sky-200 text-sky-950 border border-sky-300 disabled:opacity-50 rounded text-sm font-medium"
          >
            {running ? "Running..." : "Start Mission"}
          </button>
        </div>
      </header>

      {errorMsg && (
        <div className="bg-rose-950/70 border border-rose-700 text-rose-200 px-4 py-2 rounded text-xs">
          {errorMsg}
        </div>
      )}

      {/* Commander Intent */}
      <section className="bg-gray-50 border border-gray-300 rounded-lg p-3 flex flex-wrap items-center gap-3">
        <span className="text-xs font-semibold uppercase tracking-wider text-sky-700">
          Commander Intent:
        </span>
        <input
          type="text"
          value={orderText}
          onChange={(e) => setOrderText(e.target.value)}
          className="flex-1 min-w-[260px] bg-white border border-gray-300 rounded px-3 py-1.5 text-sm"
        />
        <button
          onClick={parseIntent}
          className="px-3 py-1.5 bg-indigo-200 hover:bg-indigo-300 rounded text-xs font-medium"
        >
          Parse with AI
        </button>
        {intentStatus && <span className="text-xs text-gray-600">{intentStatus}</span>}
      </section>

      {/* Main 3-Column Grid */}
      <div className="grid grid-cols-1 lg:grid-cols-3 gap-5">
        {/* 3D/2D Tactical Viewport */}
        <section className="bg-gray-50 border border-gray-300 rounded-lg p-4 space-y-2">
          <div className="flex items-center justify-between">
            <h2 className="text-sm font-semibold uppercase tracking-wider text-gray-600">
              {viewMode === "3D" ? "3D Tactical Viewport (NED)" : "2D Tactical Map (NED)"}
            </h2>
            <div className="flex items-center gap-1 text-xs">
              <button
                onClick={() => setIsExpanded(true)}
                className="px-2 py-0.5 bg-gray-200 hover:bg-gray-300 text-black rounded"
              >
                Expand 3D
              </button>
              <button
                onClick={() => setViewMode((m) => (m === "3D" ? "2D" : "3D"))}
                className="px-2 py-0.5 bg-sky-100/80 hover:bg-sky-200 text-sky-950 border border-sky-300 rounded font-semibold"
              >
                {viewMode === "3D" ? "2D" : "3D"}
              </button>
              {viewMode === "3D" && (
                <button
                  onClick={() => setYawDeg((y) => (y + 30) % 360)}
                  className="px-2 py-0.5 bg-gray-200 hover:bg-gray-300 text-black rounded"
                >
                  Rotate
                </button>
              )}
              <button
                onClick={() => setZoom((z) => Math.min(4, +(z * 1.25).toFixed(2)))}
                className="px-2 py-0.5 bg-gray-200 hover:bg-gray-300 text-black rounded"
              >
                +
              </button>
              <button
                onClick={() => setZoom((z) => Math.max(0.4, +(z / 1.25).toFixed(2)))}
                className="px-2 py-0.5 bg-gray-200 hover:bg-gray-300 text-black rounded"
              >
                -
              </button>
              <button
                onClick={() => {
                  setZoom(1.0);
                  setPan({ x: 0, y: 0 });
                  setTrail([[0, 0]]);
                  setWorld(null);
                  setCommand(null);
                  setLogs([]);
                  setRunning(false);
                }}
                className="px-2 py-0.5 bg-gray-200 hover:bg-gray-300 text-black rounded"
              >
                Reset
              </button>
            </div>
          </div>
          {viewMode === "3D" ? (
            <TerrainViewport3D
              waypoints={waypoints}
              nfzs={nfzs}
              trail={trail}
              world={world}
              terrainSeed={orderText}
            />
          ) : (
          <svg
            viewBox="0 0 240 240"
            className="w-full bg-white rounded border border-gray-300 cursor-grab active:cursor-grabbing"
            onWheel={(e) => {
              e.preventDefault();
              setZoom((z) => Math.max(0.4, Math.min(4, z * (e.deltaY < 0 ? 1.1 : 0.9))));
            }}
            onMouseDown={(e) => setDragStart({ x: e.clientX - pan.x, y: e.clientY - pan.y })}
            onMouseMove={(e) => {
              if (dragStart) setPan({ x: e.clientX - dragStart.x, y: e.clientY - dragStart.y });
            }}
            onMouseUp={() => setDragStart(null)}
            onMouseLeave={() => setDragStart(null)}
          >
            {(nfzs ?? []).map((poly, idx) => {
              const proj3d = (n, e, d = 0) => {
                if (viewMode === "2D") return toSvg(n, e);
                const rad = (yawDeg * Math.PI) / 180;
                const rx = e * Math.cos(rad) - n * Math.sin(rad);
                const ry = e * Math.sin(rad) + n * Math.cos(rad);
                return [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + d * 4 * zoom + pan.y];
              };
              const basePts = poly.map(([n, e]) => proj3d(n, e, 0));
              if (viewMode === "2D") {
                return (
                  <polygon
                    key={idx}
                    points={basePts.map((p) => p.join(",")).join(" ")}
                    fill="rgba(244, 63, 94, 0.25)"
                    stroke="#f43f5e"
                    strokeWidth="1.5"
                  />
                );
              }
              const topPts = poly.map(([n, e]) => proj3d(n, e, -10));
              return (
                <g key={idx}>
                  <polygon
                    points={basePts.map((p) => p.join(",")).join(" ")}
                    fill="rgba(244, 63, 94, 0.15)"
                    stroke="#f43f5e"
                    strokeWidth="1"
                  />
                  {basePts.map((bp, i) => (
                    <line
                      key={i}
                      x1={bp[0]}
                      y1={bp[1]}
                      x2={topPts[i][0]}
                      y2={topPts[i][1]}
                      stroke="#f43f5e"
                      strokeWidth="1"
                      strokeOpacity="0.7"
                    />
                  ))}
                  <polygon
                    points={topPts.map((p) => p.join(",")).join(" ")}
                    fill="rgba(244, 63, 94, 0.28)"
                    stroke="#fb7185"
                    strokeWidth="1.5"
                  />
                </g>
              );
            })}
            <polyline
              fill="none"
              stroke="#334155"
              strokeWidth="1.5"
              strokeDasharray="4 3"
              points={(waypoints ?? []).map(([n, e, d = -5]) => {
                if (viewMode === "2D") return toSvg(n, e).join(",");
                const rad = (yawDeg * Math.PI) / 180;
                const rx = e * Math.cos(rad) - n * Math.sin(rad);
                const ry = e * Math.sin(rad) + n * Math.cos(rad);
                return [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + d * 4 * zoom + pan.y].join(",");
              }).join(" ")}
            />
            {(waypoints ?? []).slice(0, -1).map(([n, e, d = -5], idx) => {
              const rad = (yawDeg * Math.PI) / 180;
              const rx = e * Math.cos(rad) - n * Math.sin(rad);
              const ry = e * Math.sin(rad) + n * Math.cos(rad);
              const [cx, cy] = viewMode === "2D"
                ? toSvg(n, e)
                : [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + d * 4 * zoom + pan.y];
              const [gx, gy] = viewMode === "2D"
                ? [cx, cy]
                : [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + pan.y];
              return (
                <g key={idx}>
                  {viewMode === "3D" && (
                    <line x1={gx} y1={gy} x2={cx} y2={cy} stroke="#475569" strokeWidth="1" strokeDasharray="2 2" />
                  )}
                  <circle cx={cx} cy={cy} r="4" fill="#38bdf8" />
                  <text x={cx + 6} y={cy + 3} fontSize="9" fill="#94a3b8">
                    WP{idx} ({-d}m)
                  </text>
                </g>
              );
            })}
            <polyline
              fill="none"
              stroke="#10b981"
              strokeWidth="2"
              points={trail.map(([n, e, d = 0]) => {
                if (viewMode === "2D") return toSvg(n, e).join(",");
                const rad = (yawDeg * Math.PI) / 180;
                const rx = e * Math.cos(rad) - n * Math.sin(rad);
                const ry = e * Math.sin(rad) + n * Math.cos(rad);
                return [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + d * 4 * zoom + pan.y].join(",");
              }).join(" ")}
            />
            {(() => {
              const [un, ue, ud = 0] = world?.position_ned ?? [0, 0, 0];
              const rad = (yawDeg * Math.PI) / 180;
              const rx = ue * Math.cos(rad) - un * Math.sin(rad);
              const ry = ue * Math.sin(rad) + un * Math.cos(rad);
              const [ux, uy] = viewMode === "2D"
                ? toSvg(un, ue)
                : [120 + (rx * 6 * zoom) + pan.x, 160 + (ry * 3 * zoom) + ud * 4 * zoom + pan.y];
              return <circle cx={ux} cy={uy} r="6" fill="#f59e0b" stroke="#fff" strokeWidth="1.5" />;
            })()}
          </svg>
          )}
          <div className="text-xs text-gray-600 flex justify-between">
            <span>Red: NFZ</span>
            <span>Green: Flight</span>
            <span>Amber: UAV</span>
          </div>
        </section>

        {/* Hyperparameters, Telemetry & Fault Injection */}
        <section className="bg-gray-50 border border-gray-300 rounded-lg p-4 space-y-4">
          <div>
            <h2 className="text-sm font-semibold uppercase tracking-wider text-gray-600 mb-2">
              GNC & Safety Hyperparameters
            </h2>
            <div className="grid grid-cols-2 gap-2 text-xs">
              {[
                ["Geofence (m)", "geofence_radius_m", 10, 500, 5],
                ["Min Alt AGL (m)", "min_alt_agl_m", 1, 20, 0.5],
                ["Max Alt AGL (m)", "max_alt_agl_m", 10, 150, 5],
                ["Bingo Reserve (%)", "bingo_reserve_pct", 5, 40, 1],
                ["A* Grid Step (m)", "astar_grid_m", 0.5, 5, 0.5],
                ["Arrival Radius (m)", "arrival_radius_m", 0.5, 5, 0.5],
                ["Heartbeat Max (ms)", "max_heartbeat_ms", 250, 5000, 250],
                ["Wind North (m/s)", "wind_n_mps", -15, 15, 0.5],
                ["Wind East (m/s)", "wind_e_mps", -15, 15, 0.5],
              ].map(([label, key, min, max, step]) => (
                <label key={key} className="bg-white p-2 rounded border border-gray-300 flex flex-col gap-1">
                  <span className="text-gray-600">{label}</span>
                  <input
                    type="number"
                    min={min}
                    max={max}
                    step={step}
                    value={params[key]}
                    onChange={(e) => setParams({ ...params, [key]: Number(e.target.value) })}
                    className="bg-gray-50 border border-gray-300 rounded px-2 py-0.5 text-black font-mono"
                  />
                </label>
              ))}
              <label className="bg-white p-2 rounded border border-gray-300 flex flex-col gap-1">
                <span className="text-gray-600">Lost-Link Policy</span>
                <select
                  value={params.lost_link_policy}
                  onChange={(e) => setParams({ ...params, lost_link_policy: e.target.value })}
                  className="bg-gray-50 border border-gray-300 rounded px-2 py-0.5 text-black font-mono"
                >
                  <option value="RTB">RTB</option>
                  <option value="HOLD">HOLD</option>
                  <option value="CONTINUE">CONTINUE</option>
                </select>
              </label>
            </div>
          </div>

          <div>
            <h2 className="text-sm font-semibold uppercase tracking-wider text-gray-600 mb-2">
              Telemetry & Output
            </h2>
            <div className="text-xs space-y-1 font-mono bg-white p-3 rounded border border-gray-300">
              <div>Pos (N,E,D): [{world?.position_ned?.map((v) => v.toFixed(1)).join(", ") ?? "0, 0, 0"}]</div>
              <div>
                Battery: {world?.battery_pct?.toFixed(1) ?? "100.0"}%{" "}
                <span className="text-gray-600">(Bingo RTB: {bingoFuel.toFixed(1)}%)</span>
              </div>
              <div>
                Camera:{" "}
                <span className={world?.frame_drop_active ? "text-rose-700 font-bold" : "text-emerald-700"}>
                  {world?.frame_drop_active ? "FRAME DROP (FAULT)" : "OK"}
                </span>
              </div>
              <div>
                Executor: <span className="text-sky-700">{command?.mode ?? "—"}</span> → [
                {command?.setpoint_ned?.map((v) => v.toFixed(1)).join(", ") ?? "—"}]
              </div>
            </div>
          </div>

          <div className="pt-2 border-t border-gray-300 flex items-center gap-2">
            <input
              type="number"
              step="0.5"
              min="0.5"
              max="2.0"
              value={faultDuration}
              onChange={(e) => setFaultDuration(e.target.value)}
              className="w-20 bg-white border border-gray-300 rounded px-2 py-1 text-sm"
            />
            <button
              onClick={injectFault}
              className="px-3 py-1.5 bg-rose-400 hover:bg-rose-500 rounded text-xs font-medium"
            >
              Inject Camera Drop (s)
            </button>
          </div>
        </section>

        {/* Live Agent Reasoning */}
        <section className="bg-gray-50 border border-gray-300 rounded-lg p-4 flex flex-col h-[460px]">
          <h2 className="text-sm font-semibold uppercase tracking-wider text-gray-600 mb-2">
            Live Agent Decisions (SSE)
          </h2>
          <div className="flex-1 overflow-y-auto font-mono text-xs space-y-1.5 bg-white p-3 rounded border border-gray-300">
            {logs.length === 0 ? (
              <div className="text-gray-500">Click "Start Mission" to watch the 5-stage pipeline...</div>
            ) : (
              logs.map((line, i) => (
                <div
                  key={i}
                  className={
                    line.includes("VETO") || line.includes("FAULT")
                      ? "text-rose-700 font-semibold"
                      : "text-slate-200"
                  }
                >
                  {line}
                </div>
              ))
            )}
          </div>
        </section>
      </div>
      {/* High-Resolution 3D Subwindow */}
      {isExpanded && (
        <div className="fixed inset-0 z-50 bg-white/85 backdrop-blur-sm flex items-center justify-center p-6">
          <div className="bg-gray-50 border border-gray-300 rounded-xl p-4 w-full max-w-5xl space-y-3 shadow-2xl">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <h3 className="text-sm font-semibold uppercase tracking-wider text-gray-800">
                High-Resolution 3D Tactical Terrain Viewport (NED)
              </h3>
              <div className="flex items-center gap-2 text-xs">
                <button
                  onClick={startMission}
                  disabled={running}
                  className="px-3 py-1 bg-sky-100/80 hover:bg-sky-200 text-sky-950 border border-sky-300 disabled:opacity-50 rounded font-semibold"
                >
                  {running ? "Running..." : "Start Mission"}
                </button>
                <button
                  onClick={injectFault}
                  className="px-3 py-1 bg-amber-100/80 hover:bg-amber-200 text-amber-950 border border-amber-300 rounded font-semibold"
                >
                  Inject Drop ({faultDuration}s)
                </button>
                <button
                  onClick={() => {
                    setTrail([[0, 0, 0]]);
                    setWorld(null);
                    setCommand(null);
                    setLogs([]);
                    setRunning(false);
                  }}
                  className="px-3 py-1 bg-gray-200 hover:bg-gray-300 text-black rounded font-semibold"
                >
                  Reset
                </button>
                <button
                  onClick={() => setIsExpanded(false)}
                  className="px-3 py-1 bg-rose-200 hover:bg-rose-300 text-black rounded font-semibold"
                >
                  Close
                </button>
              </div>
            </div>
            <TerrainViewport3D
              waypoints={waypoints}
              nfzs={nfzs}
              trail={trail}
              world={world}
              terrainSeed={orderText}
              width={1024}
              height={620}
            />
          </div>
        </div>
      )}
    </div>
  );
}
