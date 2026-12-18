import React, { useEffect, useRef, useState } from "react";
import mqtt from "mqtt";
import { ArrowDown, ArrowUp, Download, Moon, Sun } from "lucide-react";

const CHANNELS = [
  { ch: 0, gpio: "GPIO 26", name: "LOAD 1", nominalW: 1.2 },
  { ch: 1, gpio: "GPIO 25", name: "LOAD 2", nominalW: 1.8 },
  { ch: 2, gpio: "GPIO 33", name: "LOAD 3", nominalW: 2.5 },
  { ch: 3, gpio: "GPIO 32", name: "LOAD 4", nominalW: 3.6 },
];

const MAX_POINTS = 60;
const HYSTERESIS_W = 1.5;
const HEARTBEAT_TIMEOUT_MS = 5000;
const DEFAULT_BUDGET_W = 10.0;
const MIN_BUDGET_W = 1.0;
const MAX_BUDGET_W = 24.0;

export default function App() {
  const [theme, setTheme] = useState(() => localStorage.getItem("slm-theme") || "light");
  const [topicInput, setTopicInput] = useState("smartload/demo01");
  const [activeTopic, setActiveTopic] = useState("smartload/demo01");
  const [brokerConnected, setBrokerConnected] = useState(false);
  const [lastPacketMs, setLastPacketMs] = useState(0);
  const [nowMs, setNowMs] = useState(Date.now());

  const [telemetry, setTelemetry] = useState({
    voltage: 12.0,
    current: 0.0,
    power: 0.0,
    limit: DEFAULT_BUDGET_W,
    effLimit: DEFAULT_BUDGET_W,
    mode: "AUTO",
    prio: [0, 1, 2, 3],
    relays: [1, 1, 1, 1],
    shed: [0, 0, 0, 0],
    alert: "Awaiting ESP32 telemetry",
  });

  const [draftLimit, setDraftLimit] = useState(DEFAULT_BUDGET_W);
  const [isLimitDirty, setIsLimitDirty] = useState(false);
  const [pendingLimit, setPendingLimit] = useState(null);

  const [draftPrio, setDraftPrio] = useState([0, 1, 2, 3]);
  const [isPrioDirty, setIsPrioDirty] = useState(false);

  const [p1ArmedCh, setP1ArmedCh] = useState(null);

  const [energyWh, setEnergyWh] = useState(0);
  const [peakW, setPeakW] = useState(0);
  const [shedCount, setShedCount] = useState(0);
  const [sampleStats, setSampleStats] = useState({ total: 0, withinBudget: 0 });
  const [history, setHistory] = useState([]);
  const [csvRows, setCsvRows] = useState([]);
  const [logs, setLogs] = useState([]);

  const clientRef = useRef(null);
  const canvasRef = useRef(null);
  const isLimitDirtyRef = useRef(false);
  const pendingLimitRef = useRef(null);
  const isPrioDirtyRef = useRef(false);
  const lastAlertRef = useRef("");
  const lastSampleTsRef = useRef(0);
  const sessionStartRef = useRef(0);

  useEffect(() => {
    document.documentElement.setAttribute("data-theme", theme);
    localStorage.setItem("slm-theme", theme);
  }, [theme]);

  useEffect(() => { isLimitDirtyRef.current = isLimitDirty; }, [isLimitDirty]);
  useEffect(() => { pendingLimitRef.current = pendingLimit; }, [pendingLimit]);
  useEffect(() => { isPrioDirtyRef.current = isPrioDirty; }, [isPrioDirty]);

  useEffect(() => {
    const timer = setInterval(() => setNowMs(Date.now()), 1000);
    return () => clearInterval(timer);
  }, []);

  useEffect(() => {
    if (p1ArmedCh === null) return;
    const t = setTimeout(() => setP1ArmedCh(null), 4000);
    return () => clearTimeout(t);
  }, [p1ArmedCh]);

  const addLog = (msg) => {
    const time = new Date().toLocaleTimeString([], {
      hour: "2-digit",
      minute: "2-digit",
      second: "2-digit",
    });
    setLogs((prev) => [{ time, msg, id: `${Date.now()}-${Math.random()}` }, ...prev].slice(0, 40));
  };

  useEffect(() => {
    setBrokerConnected(false);
    setLastPacketMs(0);

    const client = mqtt.connect("wss://broker.hivemq.com:8884/mqtt", {
      clientId: "SLM-UI-" + Math.random().toString(16).slice(2, 8),
      clean: true,
      reconnectPeriod: 3000,
    });
    clientRef.current = client;

    client.on("connect", () => {
      setBrokerConnected(true);
      client.subscribe(`${activeTopic}/telemetry`, { qos: 0 });
      addLog(`MQTT subscribed: ${activeTopic}/telemetry`);
    });

    client.on("close", () => setBrokerConnected(false));
    client.on("offline", () => setBrokerConnected(false));

    client.on("message", (_topic, payload) => {
      try {
        const data = JSON.parse(payload.toString());
        const now = Date.now();
        const nextLimit = Number(data.limit ?? DEFAULT_BUDGET_W);
        const nextEffLimit = Number(data.effLimit ?? nextLimit);
        const nextPrio =
          Array.isArray(data.prio) && data.prio.length === CHANNELS.length
            ? data.prio
            : [0, 1, 2, 3];

        const next = {
          voltage: Number(data.voltage ?? 12.0),
          current: Number(data.current ?? 0.0),
          power: Number(data.power ?? 0.0),
          limit: nextLimit,
          effLimit: nextEffLimit,
          mode: data.mode || "AUTO",
          prio: nextPrio,
          relays:
            Array.isArray(data.relays) && data.relays.length >= CHANNELS.length
              ? data.relays.slice(0, CHANNELS.length)
              : [1, 1, 1, 1],
          shed:
            Array.isArray(data.shed) && data.shed.length >= CHANNELS.length
              ? data.shed.slice(0, CHANNELS.length)
              : [0, 0, 0, 0],
          alert: data.alert || "System nominal",
        };

        if (lastSampleTsRef.current > 0) {
          const dtHours = Math.min(5, (now - lastSampleTsRef.current) / 1000) / 3600;
          setEnergyWh((prev) => prev + next.power * dtHours);
        }
        lastSampleTsRef.current = now;

        setPeakW((prev) => (next.power > prev ? next.power : prev));
        setSampleStats((prev) => ({
          total: prev.total + 1,
          withinBudget: prev.withinBudget + (next.power <= nextEffLimit ? 1 : 0),
        }));
        setLastPacketMs(now);
        setTelemetry(next);

        if (pendingLimitRef.current !== null) {
          if (Math.abs(nextLimit - pendingLimitRef.current) < 0.05) {
            setPendingLimit(null);
            setIsLimitDirty(false);
            setDraftLimit(nextLimit);
          }
        } else if (!isLimitDirtyRef.current) {
          setDraftLimit(nextLimit);
        }

        if (!isPrioDirtyRef.current) {
          setDraftPrio(nextPrio);
        }

        if (next.alert !== lastAlertRef.current) {
          lastAlertRef.current = next.alert;
          addLog(next.alert);
          if (next.alert.toLowerCase().includes("shed")) {
            setShedCount((c) => c + 1);
          }
        }

        if (sessionStartRef.current === 0) sessionStartRef.current = now;
        const elapsedSec = Math.max(0, Math.round((now - sessionStartRef.current) / 1000));
        setHistory((prev) => [...prev, { p: next.power, lim: nextEffLimit, t: elapsedSec }].slice(-MAX_POINTS));
        setCsvRows((prev) =>
          [
            ...prev,
            {
              ts: new Date(now).toISOString(),
              v: next.voltage.toFixed(2),
              i: next.current.toFixed(3),
              p: next.power.toFixed(2),
              lim: nextEffLimit.toFixed(1),
              r: next.relays.join(""),
              alert: next.alert.replace(/,/g, ";"),
            },
          ].slice(-600)
        );
      } catch {
        // Ignore malformed packets
      }
    });

    return () => client.end(true);
  }, [activeTopic]);

  // Real-time strip chart
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;

    const isDark = theme === "dark";
    const gridCol = isDark ? "#252d3b" : "#e5e9ef";
    const textCol = isDark ? "#8492a6" : "#64748b";
    const hystCol = isDark ? "rgba(251, 191, 36, 0.08)" : "rgba(180, 83, 9, 0.08)";
    const lineCol = isDark ? "#38bdf8" : "#0c4a6e";
    const errCol = isDark ? "#f87171" : "#b91c1c";

    const draw = () => {
      const dpr = window.devicePixelRatio || 1;
      const rect = canvas.getBoundingClientRect();
      canvas.width = rect.width * dpr;
      canvas.height = rect.height * dpr;
      const ctx = canvas.getContext("2d");
      ctx.scale(dpr, dpr);

      const w = rect.width;
      const h = rect.height;
      const pad = { top: 14, right: 14, bottom: 24, left: 38 };
      const cw = w - pad.left - pad.right;
      const ch = h - pad.top - pad.bottom;
      const peakPlot = Math.max(
        telemetry.effLimit,
        ...history.map((pt) => pt.p),
        11
      );
      const maxW = Math.max(12, Math.ceil((peakPlot + 2) / 2) * 2);

      ctx.clearRect(0, 0, w, h);

      ctx.strokeStyle = gridCol;
      ctx.fillStyle = textCol;
      ctx.font = '10px "JetBrains Mono", monospace';
      ctx.lineWidth = 1;

      const stepW = maxW <= 16 ? 2 : maxW <= 30 ? 5 : 10;
      for (let v = 0; v <= maxW; v += stepW) {
        const y = pad.top + ch - (v / maxW) * ch;
        ctx.beginPath();
        ctx.moveTo(pad.left, y);
        ctx.lineTo(w - pad.right, y);
        ctx.stroke();
        ctx.fillText(`${v}W`, 4, y + 3);
      }

      const winStart = history.length > 0 ? history[0].t : 0;
      const winEnd = history.length > 1 ? Math.max(winStart + 60, history[history.length - 1].t) : 60;
      for (let s = 0; s <= 4; s++) {
        const x = pad.left + (s / 4) * cw;
        ctx.beginPath();
        ctx.moveTo(x, pad.top);
        ctx.lineTo(x, pad.top + ch);
        ctx.stroke();
        const sec = Math.round(winStart + (s / 4) * (winEnd - winStart));
        const label = `${sec}s`;
        ctx.fillText(label, s === 4 ? x - 18 : x - 8, h - 6);
      }

      const effLim = telemetry.effLimit;
      const limY = pad.top + ch - (Math.min(effLim, maxW) / maxW) * ch;
      const hystY = pad.top + ch - (Math.min(Math.max(0, effLim - HYSTERESIS_W), maxW) / maxW) * ch;
      ctx.fillStyle = hystCol;
      ctx.fillRect(pad.left, limY, cw, hystY - limY);

      ctx.save();
      ctx.strokeStyle = errCol;
      ctx.setLineDash([4, 4]);
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(pad.left, limY);
      ctx.lineTo(w - pad.right, limY);
      ctx.stroke();
      ctx.restore();

      if (history.length < 2) return;

      const latest = history[history.length - 1].p;
      const stroke = latest > effLim ? errCol : lineCol;

      ctx.beginPath();
      history.forEach((pt, idx) => {
        const x = pad.left + (idx / (MAX_POINTS - 1)) * cw;
        const y = pad.top + ch - (Math.min(pt.p, maxW) / maxW) * ch;
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 2.2;
      ctx.stroke();

      const lx = pad.left + ((history.length - 1) / (MAX_POINTS - 1)) * cw;
      const ly = pad.top + ch - (Math.min(latest, maxW) / maxW) * ch;
      ctx.beginPath();
      ctx.arc(lx, ly, 3.5, 0, Math.PI * 2);
      ctx.fillStyle = stroke;
      ctx.fill();
    };

    draw();
    window.addEventListener("resize", draw);
    return () => window.removeEventListener("resize", draw);
  }, [history, telemetry.effLimit, theme]);

  const sendCmd = (cmd) => {
    const client = clientRef.current;
    if (!client || !client.connected) {
      addLog("Cannot send command — broker offline");
      return false;
    }
    client.publish(`${activeTopic}/control`, cmd, { qos: 1 });
    addLog(`Command -> ${cmd}`);
    return true;
  };

  const updateDraftLimit = (val) => {
    const clamped = Math.max(MIN_BUDGET_W, Math.min(MAX_BUDGET_W, Number(val.toFixed(1))));
    setDraftLimit(clamped);
    setIsLimitDirty(true);
  };

  const handleApplyLimit = () => {
    const val = Number(draftLimit.toFixed(1));
    if (sendCmd(`LIMIT:${val.toFixed(1)}`)) {
      setPendingLimit(val);
      setTimeout(() => setPendingLimit((cur) => (cur === val ? null : cur)), 3000);
    }
  };

  const handleMovePriority = (rankIdx, delta) => {
    const target = rankIdx + delta;
    if (target < 0 || target >= CHANNELS.length) return;
    const next = [...draftPrio];
    const tmp = next[rankIdx];
    next[rankIdx] = next[target];
    next[target] = tmp;
    setDraftPrio(next);
    setIsPrioDirty(true);
  };

  const handleApplyPriority = () => {
    if (sendCmd(`PRIO:${draftPrio.join(",")}`)) {
      setIsPrioDirty(false);
    }
  };

  const handleToggleChannel = (ch, isRank1) => {
    const isOn = telemetry.relays[ch] === 1;
    if (isRank1 && isOn && p1ArmedCh !== ch) {
      setP1ArmedCh(ch);
      return;
    }
    setP1ArmedCh(null);
    sendCmd(`TOGGLE:${ch + 1}`);
  };

  const handleExportCsv = () => {
    if (csvRows.length === 0) return;
    const header = "timestamp,voltage_V,current_A,power_W,energy_budget_W,relay_mask,alert";
    const body = csvRows
      .map((r) => `${r.ts},${r.v},${r.i},${r.p},${r.lim},${r.r},${r.alert}`)
      .join("\n");
    const blob = new Blob([`${header}\n${body}`], { type: "text/csv;charset=utf-8;" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `smartload-telemetry-${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleTopicSwitch = (e) => {
    e.preventDefault();
    const cleaned = topicInput.trim();
    if (cleaned && cleaned !== activeTopic) {
      setHistory([]);
      setIsLimitDirty(false);
      setIsPrioDirty(false);
      setActiveTopic(cleaned);
    }
  };

  const isEspOnline = lastPacketMs > 0 && nowMs - lastPacketMs < HEARTBEAT_TIMEOUT_MS;
  const staleSec = lastPacketMs > 0 ? Math.floor((nowMs - lastPacketMs) / 1000) : null;
  let connCls = "offline";
  let connTxt = "OFFLINE";
  if (brokerConnected && isEspOnline) {
    connCls = "online";
    connTxt = "ESP32 LIVE";
  } else if (brokerConnected && lastPacketMs === 0) {
    connCls = "warn";
    connTxt = "WAIT ESP32";
  } else if (brokerConnected && !isEspOnline) {
    connCls = "offline";
    connTxt = `OFFLINE (${staleSec}s)`;
  }

  const isOverload = telemetry.power > telemetry.effLimit;
  const capPct = Math.round((telemetry.power / Math.max(0.1, telemetry.effLimit)) * 100);
  const headroomW = telemetry.effLimit - telemetry.power;
  const shedPowerW = CHANNELS.reduce(
    (sum, meta, idx) => sum + (telemetry.shed[idx] === 1 ? meta.nominalW : 0),
    0
  );
  const activeLoadsCount = telemetry.relays.filter((r) => r === 1).length;
  const compliancePct =
    sampleStats.total > 0
      ? Math.round((sampleStats.withinBudget / sampleStats.total) * 100)
      : null;

  return (
    <div className="workbench">
      {/* Top Bar */}
      <header className="topbar">
        <div className="topbar-left">
          <span className="brand-title">GridCtrl</span>
        </div>

        <div className="topbar-right">
          <button
            type="button"
            className="tool-btn"
            onClick={handleExportCsv}
            disabled={csvRows.length === 0}
            title="Export telemetry CSV"
          >
            <Download size={13} />
            <span>CSV ({csvRows.length})</span>
          </button>

          <button
            type="button"
            className="tool-btn"
            onClick={() => setTheme((t) => (t === "light" ? "dark" : "light"))}
            title="Toggle light/dark theme"
          >
            {theme === "light" ? <Moon size={13} /> : <Sun size={13} />}
            <span>{theme === "light" ? "Dark" : "Light"}</span>
          </button>
        </div>
      </header>

      {/* Full-Width 6-Cell Telemetry Strip */}
      <section className="kpi-strip">
        <div className="kpi-cell">
          <span className="kpi-lbl">SYSTEM DEMAND</span>
          <span className={`kpi-val ${isOverload ? "err" : ""}`}>
            {telemetry.power.toFixed(2)} W
          </span>
          <span className="kpi-sub">{capPct}% of budget</span>
        </div>

        <div className="kpi-cell">
          <span className="kpi-lbl">LOAD CURRENT</span>
          <span className="kpi-val">{telemetry.current.toFixed(2)} A</span>
          <span className="kpi-sub">Main bus shunt</span>
        </div>

        <div className="kpi-cell">
          <span className="kpi-lbl">BUS VOLTAGE</span>
          <span className="kpi-val">{telemetry.voltage.toFixed(2)} V</span>
          <span className="kpi-sub">12 V DC bus</span>
        </div>

        <div className="kpi-cell">
          <span className="kpi-lbl">ENERGY BUDGET</span>
          <span className="kpi-val">{telemetry.effLimit.toFixed(1)} W</span>
          <span className="kpi-sub">
            {headroomW >= 0
              ? `Headroom: +${headroomW.toFixed(1)} W`
              : `Over by ${Math.abs(headroomW).toFixed(1)} W`}
          </span>
        </div>

        <div className="kpi-cell">
          <span className="kpi-lbl">ENERGY / PEAK</span>
          <span className="kpi-val">{energyWh.toFixed(3)} Wh</span>
          <span className="kpi-sub">Peak: {peakW.toFixed(2)} W</span>
        </div>

        <div className="kpi-cell">
          <span className="kpi-lbl">SHED EVENTS</span>
          <span className="kpi-val">{shedCount}</span>
          <span className="kpi-sub">Session count</span>
        </div>
      </section>

      {/* Full-Width Two-Column Main Workspace */}
      <main className="main-grid">
        {/* Left Column: Strip Chart + Priority Matrix */}
        <div className="col-left">
          <section className="pane">
            <div className="pane-hdr">
              <span className="pane-title">POWER &amp; ENERGY BUDGET OVER TIME (W)</span>
              <span className="pane-meta">Status: {telemetry.alert}</span>
            </div>
            <div className="chart-box">
              <canvas ref={canvasRef} className="chart-canvas" />
            </div>
          </section>

          <section className="pane">
            <div className="pane-hdr">
              <span className="pane-title">PRIORITY LOAD MATRIX &amp; BREAKER CONTROL</span>
              {isPrioDirty ? (
                <div className="inline-actions">
                  <button type="button" className="btn sm" onClick={handleApplyPriority}>
                    Save Order
                  </button>
                  <button
                    type="button"
                    className="btn sec sm"
                    onClick={() => {
                      setDraftPrio(telemetry.prio);
                      setIsPrioDirty(false);
                    }}
                  >
                    Cancel
                  </button>
                </div>
              ) : (
                <span className="pane-meta">Use ↑ / ↓ to reorder shedding priority</span>
              )}
            </div>

            <div className="matrix">
              <div className="matrix-hdr">
                <span>PRIORITY</span>
                <span>CHANNEL</span>
                <span>ENERGY DRAIN (LOAD)</span>
                <span>NOMINAL</span>
                <span>STATE</span>
                <span style={{ textAlign: "right" }}>BREAKER</span>
              </div>

              {draftPrio.map((chIdx, rankIdx) => {
                const meta = CHANNELS[chIdx];
                if (!meta) return null;
                const isOn = telemetry.relays[chIdx] === 1;
                const isShed = telemetry.shed[chIdx] === 1;
                const isRank1 = rankIdx === 0;
                const isArmed = p1ArmedCh === chIdx;
                const tierSub = isRank1
                  ? "Protected — never auto-shed"
                  : rankIdx === CHANNELS.length - 1
                  ? "Shed tier 1 (cut first)"
                  : "Shed tier 2 (cut second)";

                return (
                  <div key={chIdx} className={`matrix-row ${isShed ? "shed" : ""}`}>
                    <div className="cell-prio">
                      <span className="prio-tag">P{rankIdx + 1}</span>
                      <div className="prio-arrows">
                        <button
                          type="button"
                          className="arrow-btn"
                          aria-label="Move priority up"
                          disabled={rankIdx === 0}
                          onClick={() => handleMovePriority(rankIdx, -1)}
                        >
                          <ArrowUp size={12} />
                        </button>
                        <button
                          type="button"
                          className="arrow-btn"
                          aria-label="Move priority down"
                          disabled={rankIdx === CHANNELS.length - 1}
                          onClick={() => handleMovePriority(rankIdx, 1)}
                        >
                          <ArrowDown size={12} />
                        </button>
                      </div>
                    </div>

                    <div className="cell-ch mono">
                      <strong>CH{chIdx + 1}</strong>{" "}
                      <span className="muted">({meta.gpio})</span>
                    </div>

                    <div className="cell-desc">
                      <div className="desc-name">{meta.name}</div>
                      <div className="desc-sub">
                        <span className="mob-meta mono">CH{chIdx + 1} · {meta.nominalW.toFixed(1)} W · </span>
                        {tierSub}
                      </div>
                    </div>

                    <div className="cell-nom mono">{meta.nominalW.toFixed(1)} W</div>

                    <div className="cell-state">
                      <span className={`state-tag ${isShed ? "shed" : isOn ? "on" : ""}`}>
                        {isShed ? "AUTO-SHED" : isOn ? "CLOSED (ON)" : "OPEN (OFF)"}
                      </span>
                    </div>

                    <div className="cell-act">
                      <button
                        type="button"
                        className={`btn sm ${isArmed ? "danger" : "sec"}`}
                        onClick={() => handleToggleChannel(chIdx, isRank1)}
                      >
                        {isArmed ? "Confirm" : isOn ? "Open" : "Close"}
                      </button>
                    </div>
                  </div>
                );
              })}
            </div>
          </section>
        </div>

        {/* Right Column: Energy Budget + Conservation Impact + Event Log */}
        <aside className="col-right">
          <section className="pane">
            <div className="pane-hdr">
              <span className="pane-title">ENERGY BUDGET</span>
              <span className="pane-meta">
                {pendingLimit !== null ? "Syncing..." : isLimitDirty ? "Unsaved" : "Synced"}
              </span>
            </div>

            <div className="limit-row">
              <span className="limit-lbl">Target Budget</span>
              <div className="stepper">
                <button type="button" onClick={() => updateDraftLimit(draftLimit - 0.5)}>-</button>
                <span>{draftLimit.toFixed(1)} W</span>
                <button type="button" onClick={() => updateDraftLimit(draftLimit + 0.5)}>+</button>
              </div>
            </div>

            <input
              type="range"
              className="std-slider"
              min={MIN_BUDGET_W}
              max={MAX_BUDGET_W}
              step="0.5"
              value={draftLimit}
              onChange={(e) => updateDraftLimit(parseFloat(e.target.value))}
            />

            <div className="btn-row">
              <button
                type="button"
                className="btn"
                style={{ flex: 1 }}
                disabled={!isLimitDirty && pendingLimit === null}
                onClick={handleApplyLimit}
              >
                {isLimitDirty ? `Apply ${draftLimit.toFixed(1)} W` : "Budget Applied"}
              </button>
              {isLimitDirty && (
                <button
                  type="button"
                  className="btn sec"
                  onClick={() => {
                    setDraftLimit(telemetry.limit);
                    setIsLimitDirty(false);
                  }}
                >
                  Cancel
                </button>
              )}
            </div>

            <div className="btn-row" style={{ marginTop: "12px" }}>
              {["AUTO", "PEAK", "MANUAL"].map((m) => (
                <button
                  key={m}
                  type="button"
                  className={`btn sm ${telemetry.mode === m ? "" : "sec"}`}
                  style={{ flex: 1 }}
                  onClick={() => sendCmd(`MODE:${m}`)}
                >
                  {m}
                </button>
              ))}
            </div>

            <div className="btn-row" style={{ marginTop: "12px" }}>
              <button
                type="button"
                className="btn danger"
                style={{ flex: 1 }}
                onClick={() => sendCmd("SHED_NONCRIT")}
              >
                Shed Non-Critical
              </button>
              <button
                type="button"
                className="btn sec"
                style={{ flex: 1 }}
                onClick={() => sendCmd("RESET")}
              >
                Restore All
              </button>
            </div>
          </section>

          <section className="pane">
            <div className="pane-hdr">
              <span className="pane-title">ENERGY CONSERVATION IMPACT</span>
              <span className="pane-meta">LIVE SESSION</span>
            </div>
            <table className="kv-table" style={{ marginTop: 0 }}>
              <tbody>
                <tr>
                  <td>Budget Headroom</td>
                  <td style={{ color: headroomW < 0 ? "var(--err)" : undefined }}>
                    {headroomW >= 0
                      ? `+${headroomW.toFixed(1)} W`
                      : `-${Math.abs(headroomW).toFixed(1)} W`}
                  </td>
                </tr>
                <tr>
                  <td>Power Saved (Auto-Shed)</td>
                  <td>{shedPowerW.toFixed(1)} W</td>
                </tr>
                <tr>
                  <td>Loads Kept Online</td>
                  <td>
                    {activeLoadsCount} / {CHANNELS.length}
                  </td>
                </tr>
                <tr>
                  <td>Budget Compliance</td>
                  <td>{compliancePct !== null ? `${compliancePct}%` : "--"}</td>
                </tr>
              </tbody>
            </table>
          </section>

          <section className="pane">
            <div className="pane-hdr">
              <span className="pane-title">SYSTEM EVENT LOG</span>
              <div className={`status-pill sm ${connCls}`}>
                <span className="dot" />
                <span>{connTxt}</span>
              </div>
            </div>
            <div className="log-box">
              {logs.length === 0 ? (
                <div className="log-line">
                  <span className="log-ts">--:--:--</span>
                  <span>Awaiting ESP32 telemetry...</span>
                </div>
              ) : (
                logs.map((entry) => (
                  <div key={entry.id} className="log-line">
                    <span className="log-ts">{entry.time}</span>
                    <span>{entry.msg}</span>
                  </div>
                ))
              )}
            </div>
          </section>
        </aside>
      </main>

      {/* Full-Width Bottom Status Bar */}
      <footer className="footbar">
        <div className="foot-left">
          <a
            href="https://atharvabedarkar.web.app/blog/B0110122026"
            target="_blank"
            rel="noopener noreferrer"
            className="foot-link"
          >
            Project Details
          </a>
        </div>

        <div className="foot-right">
          <form className="topic-bind" onSubmit={handleTopicSwitch}>
            <span className="topic-tag">TOPIC</span>
            <input
              type="text"
              value={topicInput}
              onChange={(e) => setTopicInput(e.target.value)}
              aria-label="MQTT Topic"
            />
            <button type="submit">Bind</button>
          </form>
        </div>
      </footer>
    </div>
  );
}
