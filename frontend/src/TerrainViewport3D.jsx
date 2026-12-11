import React, { useEffect, useRef, useState } from "react";

function hashString(str) {
  let h = 2166136261;
  for (let i = 0; i < (str || "").length; i++) {
    h ^= str.charCodeAt(i);
    h = Math.imul(h, 16777619);
  }
  return (h >>> 0) % 1000;
}

function terrainHeight(n, e, seedOffset = 0) {
  const s = seedOffset * 0.05;
  return (
    1.8 * Math.sin(n * 0.14 + s) * Math.cos(e * 0.14 - s) +
    0.9 * Math.sin((n + e) * 0.25 + s * 0.5) +
    0.5 * Math.cos(n * 0.35 - e * 0.2)
  );
}

export default function TerrainViewport3D({
  waypoints,
  nfzs,
  trail,
  world,
  terrainSeed = "",
  width = 420,
  height = 320,
}) {
  const canvasRef = useRef(null);
  const [yaw, setYaw] = useState(0.65);
  const [pitch, setPitch] = useState(0.55);
  const [zoom, setZoom] = useState(1.0);
  const dragRef = useRef(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const W = width;
    const H = height;
    ctx.clearRect(0, 0, W, H);

    // Dynamic bounds from waypoints + NFZs
    const ptsN = [0];
    const ptsE = [0];
    for (const [n, e] of waypoints ?? []) {
      ptsN.push(n);
      ptsE.push(e);
    }
    for (const poly of nfzs ?? []) {
      for (const [n, e] of poly) {
        ptsN.push(n);
        ptsE.push(e);
      }
    }
    const minN = Math.min(...ptsN) - 8;
    const maxN = Math.max(...ptsN) + 8;
    const minE = Math.min(...ptsE) - 8;
    const maxE = Math.max(...ptsE) + 8;
    const centerN = (minN + maxN) * 0.5;
    const centerE = (minE + maxE) * 0.5;
    const span = Math.max(20, maxN - minN, maxE - minE);
    const seedOffset = hashString(terrainSeed);

    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    const cosP = Math.cos(pitch);
    const sinP = Math.sin(pitch);
    const scale = (280 / span) * zoom;

    const project = (n, e, d) => {
      const x = e - centerE;
      const y = n - centerN;
      const z = -d; // positive up
      const rx = x * cosY - y * sinY;
      const ry = x * sinY + y * cosY;
      const rz = z * cosP - ry * sinP;
      const depth = ry * cosP + z * sinP;
      return {
        sx: W / 2 + rx * scale,
        sy: H * 0.56 - rz * scale,
        depth,
      };
    };

    // 1. Build & sort 3D DEM terrain mesh quads (painter's algorithm)
    const gridCount = 20;
    const stepN = (maxN - minN) / gridCount;
    const stepE = (maxE - minE) / gridCount;
    const quads = [];
    for (let i = 0; i < gridCount; i++) {
      const n = minN + i * stepN;
      for (let j = 0; j < gridCount; j++) {
        const e = minE + j * stepE;
        const h00 = terrainHeight(n, e, seedOffset);
        const h10 = terrainHeight(n + stepN, e, seedOffset);
        const h11 = terrainHeight(n + stepN, e + stepE, seedOffset);
        const h01 = terrainHeight(n, e + stepE, seedOffset);
        const p00 = project(n, e, -h00);
        const p10 = project(n + stepN, e, -h10);
        const p11 = project(n + stepN, e + stepE, -h11);
        const p01 = project(n, e + stepE, -h01);
        const avgDepth = (p00.depth + p10.depth + p11.depth + p01.depth) * 0.25;
        const slope = (h11 - h00) * 0.5 + (h10 - h01) * 0.3;
        const avgH = (h00 + h10 + h11 + h01) * 0.25;
        quads.push({ p00, p10, p11, p01, avgDepth, slope, avgH });
      }
    }
    quads.sort((a, b) => b.avgDepth - a.avgDepth);

    for (const q of quads) {
      const shade = Math.max(0.15, Math.min(1.0, 0.52 + q.slope * 0.22 + q.avgH * 0.06));
      const r = Math.round(45 * shade + 12);
      const g = Math.round(95 * shade + 24);
      const b = Math.round(68 * shade + 18);
      ctx.fillStyle = `rgb(${r},${g},${b})`;
      ctx.strokeStyle = `rgba(148,163,184,0.12)`;
      ctx.lineWidth = 0.5;
      ctx.beginPath();
      ctx.moveTo(q.p00.sx, q.p00.sy);
      ctx.lineTo(q.p10.sx, q.p10.sy);
      ctx.lineTo(q.p11.sx, q.p11.sy);
      ctx.lineTo(q.p01.sx, q.p01.sy);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }

    // 2. 3D Extruded NFZ Volumes
    for (const poly of nfzs ?? []) {
      if (poly.length < 3) continue;
      const base = poly.map(([n, e]) => project(n, e, 0));
      const top = poly.map(([n, e]) => project(n, e, -12));
      ctx.fillStyle = "rgba(244, 63, 94, 0.22)";
      ctx.strokeStyle = "#f43f5e";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      base.forEach((p, i) => (i === 0 ? ctx.moveTo(p.sx, p.sy) : ctx.lineTo(p.sx, p.sy)));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      for (let i = 0; i < base.length; i++) {
        ctx.beginPath();
        ctx.moveTo(base[i].sx, base[i].sy);
        ctx.lineTo(top[i].sx, top[i].sy);
        ctx.stroke();
      }

      ctx.fillStyle = "rgba(244, 63, 94, 0.30)";
      ctx.strokeStyle = "#fb7185";
      ctx.beginPath();
      top.forEach((p, i) => (i === 0 ? ctx.moveTo(p.sx, p.sy) : ctx.lineTo(p.sx, p.sy)));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }

    // 3. Planned 3D Waypoint Path + Altitude Stems
    if ((waypoints ?? []).length > 0) {
      ctx.save();
      ctx.setLineDash([4, 3]);
      ctx.strokeStyle = "#64748b";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      waypoints.forEach(([n, e, d = -5], i) => {
        const p = project(n, e, d);
        if (i === 0) ctx.moveTo(p.sx, p.sy);
        else ctx.lineTo(p.sx, p.sy);
      });
      ctx.stroke();
      ctx.restore();

      waypoints.slice(0, -1).forEach(([n, e, d = -5], idx) => {
        const p = project(n, e, d);
        const g = project(n, e, -terrainHeight(n, e, seedOffset));
        ctx.strokeStyle = "rgba(148,163,184,0.45)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(g.sx, g.sy);
        ctx.lineTo(p.sx, p.sy);
        ctx.stroke();

        ctx.fillStyle = "#38bdf8";
        ctx.beginPath();
        ctx.arc(p.sx, p.sy, 4, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = "#cbd5e1";
        ctx.font = "10px monospace";
        ctx.fillText(`WP${idx} (${-d}m)`, p.sx + 6, p.sy + 3);
      });
    }

    // 4. Live 3D Flight Trail
    if ((trail ?? []).length > 1) {
      ctx.strokeStyle = "#10b981";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      trail.forEach(([n, e, d = 0], i) => {
        const p = project(n, e, d);
        if (i === 0) ctx.moveTo(p.sx, p.sy);
        else ctx.lineTo(p.sx, p.sy);
      });
      ctx.stroke();
    }

    // 5. Live 3D UAV Marker
    const [un, ue, ud = 0] = world?.position_ned ?? [0, 0, 0];
    const up = project(un, ue, ud);
    ctx.fillStyle = "#f59e0b";
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(up.sx, up.sy, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }, [waypoints, nfzs, trail, world, yaw, pitch, zoom, terrainSeed]);

  return (
    <div className="relative">
      <canvas
        ref={canvasRef}
        style={{ width: "100%", height: "auto", aspectRatio: `${width} / ${height}` }}
        className="w-full bg-slate-950 rounded border border-slate-800 cursor-grab active:cursor-grabbing"
        onMouseDown={(e) => {
          dragRef.current = { x: e.clientX, y: e.clientY, yaw, pitch };
        }}
        onMouseMove={(e) => {
          if (!dragRef.current) return;
          const dx = e.clientX - dragRef.current.x;
          const dy = e.clientY - dragRef.current.y;
          setYaw(dragRef.current.yaw + dx * 0.01);
          setPitch(Math.max(0.15, Math.min(1.45, dragRef.current.pitch + dy * 0.01)));
        }}
        onMouseUp={() => {
          dragRef.current = null;
        }}
        onMouseLeave={() => {
          dragRef.current = null;
        }}
        onWheel={(e) => {
          e.preventDefault();
          setZoom((z) => Math.max(0.5, Math.min(2.8, z * (e.deltaY < 0 ? 1.1 : 0.9))));
        }}
      />
      <div className="absolute top-2 right-2 flex gap-1 text-[10px]">
        <button
          onClick={() => {
            setYaw(0.65);
            setPitch(0.55);
            setZoom(1.0);
          }}
          className="px-2 py-0.5 bg-slate-800/80 hover:bg-slate-700 rounded text-slate-200"
        >
          Reset 3D
        </button>
      </div>
    </div>
  );
}
