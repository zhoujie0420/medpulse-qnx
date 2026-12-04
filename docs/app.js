import {
  MEDPULSE_CONSTANTS,
  QNX_MEDICAL_PARTITIONS,
  FAULT_PRESETS,
  createSupervisorState,
  stepControlCycle,
  verifySelfTestMatrix,
  exportComplianceReport
} from './medpulse-engine.mjs';

const canvas = document.getElementById('telemetryCanvas');
const ctx = canvas.getContext('2d');

const HISTORY_LEN = 180;
const appState = {
  activeMode: 'nominal',
  supervisor: createSupervisorState(),
  latestTelemetry: null,
  history: [],
  ecgPhase: 0,
  frameCount: 0,
  simAccumulatorMs: 0,
  lastRafTime: performance.now(),
  logs: [],
  totalTicks: 0,
  deadlineMisses: 0,
  peakJitterUs: 0,
  latchEvents: 0
};

function appendLog(level, msg) {
  const ts = `T+${String(appState.supervisor.tickCount).padStart(4, '0')}`;
  appState.logs.unshift({ level, text: `[${ts}] ${msg}` });
  if (appState.logs.length > 40) appState.logs.pop();
  const logEl = document.getElementById('eventLog');
  if (logEl) {
    logEl.innerHTML = appState.logs
      .map((l) => `<div class="log-line ${l.level}">${escapeHtml(l.text)}</div>`)
      .join('');
  }
}

function escapeHtml(str) {
  return String(str)
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;');
}

function ecgWaveform(phase) {
  const p = phase % 1;
  // P wave
  const pWave = 0.14 * Math.exp(-Math.pow((p - 0.16) / 0.032, 2));
  // Q dip
  const qWave = -0.18 * Math.exp(-Math.pow((p - 0.30) / 0.014, 2));
  // R spike
  const rWave = 1.0 * Math.exp(-Math.pow((p - 0.335) / 0.015, 2));
  // S dip
  const sWave = -0.28 * Math.exp(-Math.pow((p - 0.37) / 0.016, 2));
  // T wave
  const tWave = 0.26 * Math.exp(-Math.pow((p - 0.56) / 0.055, 2));
  return pWave + qWave + rWave + sWave + tWave;
}

function spo2PlethWaveform(phase) {
  const p = (phase + 0.82) % 1;
  const systolic = 0.85 * Math.exp(-Math.pow((p - 0.25) / 0.09, 2));
  const dicrotic = 0.36 * Math.exp(-Math.pow((p - 0.48) / 0.11, 2));
  return systolic + dicrotic;
}

function buildInputForMode(mode, tick) {
  const preset = FAULT_PRESETS[mode] || FAULT_PRESETS.nominal;
  const wave = Math.sin(tick * 0.14) * 0.08;
  const jitterWave = Math.sin(tick * 0.37) * 2.6 + Math.cos(tick * 0.19) * 1.4;

  return {
    forceSensors: {
      chA: Number((preset.forceSensors.chA + wave).toFixed(3)),
      chB: Number((preset.forceSensors.chB + (mode === 'drift' ? 0.18 * Math.sin(tick * 0.2) : -wave * 0.7)).toFixed(3)),
      chC: Number((preset.forceSensors.chC + wave * 0.6).toFixed(3))
    },
    targetForceN: preset.targetForceN,
    targetInfusionMlh: preset.targetInfusionMlh,
    measuredPressureKpa: Number((preset.measuredPressureKpa + Math.sin(tick * 0.11) * 0.8).toFixed(2)),
    simulatedJitterUs: Number(Math.max(12, preset.simulatedJitterUs + jitterWave).toFixed(2)),
    recoveryKey: mode === 'recovery' ? MEDPULSE_CONSTANTS.RECOVERY_VERIFY_KEY : null
  };
}

function stepLiveSimulation(modeOverride = null) {
  const mode = modeOverride || appState.activeMode;
  const input = buildInputForMode(mode, appState.supervisor.tickCount + 1);
  const tel = stepControlCycle(appState.supervisor, input);
  appState.supervisor = tel.state;
  appState.latestTelemetry = tel;
  appState.totalTicks += 1;
  if (!tel.deadlineMet) appState.deadlineMisses += 1;
  if (tel.measuredJitterUs > appState.peakJitterUs) appState.peakJitterUs = tel.measuredJitterUs;
  if (tel.motorSafeLatch) appState.latchEvents += 1;

  const hrBpm = tel.motorSafeLatch ? 94 : tel.supervisorMode === 'DEGRADED_TMR' ? 81 : 72;
  const spo2Pct = tel.motorSafeLatch ? 96 : 99;
  appState.ecgPhase = (appState.ecgPhase + (hrBpm / 60) * 0.035) % 1;

  appState.history.push({
    torque: tel.commandedTorqueNcm,
    infusion: tel.commandedInfusionMlh,
    jitter: tel.measuredJitterUs,
    ecg: ecgWaveform(appState.ecgPhase),
    pleth: spo2PlethWaveform(appState.ecgPhase),
    hrBpm,
    spo2Pct,
    sensors: input.forceSensors
  });
  if (appState.history.length > HISTORY_LEN) {
    appState.history.shift();
  }

  return { tel, input, hrBpm, spo2Pct };
}

function updateDomFromTelemetry(tel, input, hrBpm, spo2Pct) {
  const modePill = document.getElementById('supervisorPill');
  modePill.dataset.mode = tel.supervisorMode;
  document.getElementById('supervisorModeText').textContent = tel.supervisorMode;

  const latchPill = document.getElementById('latchPill');
  latchPill.dataset.latched = String(tel.motorSafeLatch);
  document.getElementById('latchStateText').textContent = tel.motorSafeLatch ? 'ENGAGED (0 N·cm)' : 'DISENGAGED';
  document.getElementById('headerJitter').textContent = `${tel.measuredJitterUs.toFixed(1)} µs`;

  document.getElementById('kpiForce').textContent = tel.tmr.votedValue.toFixed(2);
  document.getElementById('kpiTmrStatus').textContent = tel.tmr.isolatedLabel
    ? `${tel.tmr.status} · Isolated ${tel.tmr.isolatedLabel}`
    : tel.tmr.status;
  document.getElementById('kpiTorque').textContent = tel.commandedTorqueNcm.toFixed(2);
  document.getElementById('kpiInfusion').textContent = tel.commandedInfusionMlh.toFixed(1);
  document.getElementById('kpiPressure').textContent = tel.measuredPressureKpa.toFixed(1);
  document.getElementById('kpiHr').textContent = String(hrBpm);
  document.getElementById('kpiSpo2').textContent = String(spo2Pct);
  document.getElementById('kpiTick').textContent = String(tel.tick);

  const compPct = appState.totalTicks
    ? (((appState.totalTicks - appState.deadlineMisses) / appState.totalTicks) * 100).toFixed(1)
    : '100.0';
  document.getElementById('kpiCompliance').textContent = compPct;

  document.getElementById('tmrSpreadTag').textContent = `Spread ${tel.tmr.maxSpread.toFixed(2)} N`;

  const channels = [
    { id: 'tmrChA', idx: 0, val: input.forceSensors.chA },
    { id: 'tmrChB', idx: 1, val: input.forceSensors.chB },
    { id: 'tmrChC', idx: 2, val: input.forceSensors.chC }
  ];
  for (const ch of channels) {
    const el = document.getElementById(ch.id);
    const badge = el.querySelector('.ch-badge');
    const valEl = el.querySelector('.tmr-ch-val');
    valEl.textContent = `${ch.val.toFixed(2)} N`;
    el.classList.remove('isolated', 'faulted');
    if (tel.tmr.status === 'TMR_FAULT_MULTI_DIVERGENCE') {
      el.classList.add('faulted');
      badge.textContent = 'DIVERGED';
    } else if (tel.tmr.isolatedChannel === ch.idx) {
      el.classList.add('isolated');
      badge.textContent = 'ISOLATED';
    } else {
      badge.textContent = 'ONLINE';
    }
  }

  const partList = document.getElementById('partitionList');
  partList.innerHTML = tel.partitionLatencies
    .map((p) => {
      const cls = p.withinBudget ? 'partition-row' : 'partition-row breach';
      return `<div class="${cls}">
        <span>${escapeHtml(p.name)} <small>(P${p.priority} ${p.policy})</small></span>
        <span>${p.latencyUs.toFixed(1)} / ${p.budgetUs} µs</span>
      </div>`;
    })
    .join('');
}

function drawGrid(x, y, w, h, rows, cols) {
  ctx.strokeStyle = 'rgba(32, 68, 92, 0.35)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let r = 1; r < rows; r++) {
    const yy = y + (h * r) / rows;
    ctx.moveTo(x, yy);
    ctx.lineTo(x + w, yy);
  }
  for (let c = 1; c < cols; c++) {
    const xx = x + (w * c) / cols;
    ctx.moveTo(xx, y);
    ctx.lineTo(xx, y + h);
  }
  ctx.stroke();
}

function drawSeries(x, y, w, h, values, minVal, maxVal, color, lineWidth = 2) {
  if (values.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.beginPath();
  const span = Math.max(1e-6, maxVal - minVal);
  for (let i = 0; i < values.length; i++) {
    const px = x + (i / (HISTORY_LEN - 1)) * w;
    const norm = (values[i] - minVal) / span;
    const py = y + h - Math.max(0, Math.min(1, norm)) * h;
    if (i === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  }
  ctx.stroke();
  ctx.restore();
}

function renderCanvas() {
  const W = canvas.width;
  const H = canvas.height;
  ctx.fillStyle = '#04080c';
  ctx.fillRect(0, 0, W, H);

  const tel = appState.latestTelemetry;
  const hist = appState.history;
  if (!tel) return;

  // Quadrant layout:
  // Top-Left: Surgical Actuator Torque + Micro-Infusion Flow
  // Bottom-Left: ECG Lead II + SpO2 Plethysmograph
  // Right Column: QNX SCHED_FIFO Partition Deadline Latency Bars
  const pad = 16;
  const leftW = 690;
  const rightX = pad + leftW + 16;
  const rightW = W - rightX - pad;

  const topBox = { x: pad, y: pad, w: leftW, h: 244 };
  const botBox = { x: pad, y: pad + 260, w: leftW, h: 248 };
  const barBox = { x: rightX, y: pad, w: rightW, h: H - pad * 2 };

  // Panel backgrounds
  for (const b of [topBox, botBox, barBox]) {
    ctx.fillStyle = '#071018';
    ctx.fillRect(b.x, b.y, b.w, b.h);
    ctx.strokeStyle = '#183346';
    ctx.lineWidth = 1;
    ctx.strokeRect(b.x, b.y, b.w, b.h);
  }

  // 1. Actuator Torque & Micro-Infusion Plot
  drawGrid(topBox.x, topBox.y + 30, topBox.w, topBox.h - 36, 4, 8);
  ctx.fillStyle = '#9cc0d2';
  ctx.font = '600 12px "SFMono-Regular", Menlo, monospace';
  ctx.fillText('ACTUATOR TORQUE (N·cm) & MICRO-INFUSION FLOW (mL/h)', topBox.x + 12, topBox.y + 20);

  // Over-torque limit reference line (42 N*cm / 45 max)
  const limitY = topBox.y + 34 + (1 - 42 / 48) * (topBox.h - 46);
  ctx.strokeStyle = 'rgba(244, 63, 94, 0.55)';
  ctx.setLineDash([5, 4]);
  ctx.beginPath();
  ctx.moveTo(topBox.x + 8, limitY);
  ctx.lineTo(topBox.x + topBox.w - 8, limitY);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = '#fda4af';
  ctx.font = '10px "SFMono-Regular", Menlo, monospace';
  ctx.fillText('TORQUE LIMIT 42 N·cm', topBox.x + topBox.w - 135, limitY - 4);

  drawSeries(
    topBox.x + 8,
    topBox.y + 34,
    topBox.w - 16,
    topBox.h - 46,
    hist.map((h) => h.infusion),
    0,
    65,
    '#38bdf8',
    2
  );
  drawSeries(
    topBox.x + 8,
    topBox.y + 34,
    topBox.w - 16,
    topBox.h - 46,
    hist.map((h) => h.torque),
    0,
    48,
    tel.motorSafeLatch ? '#f43f5e' : '#14e6c8',
    2.4
  );

  // 2. ECG Lead II + SpO2 Pleth Trace
  drawGrid(botBox.x, botBox.y + 30, botBox.w, botBox.h - 36, 4, 8);
  ctx.fillStyle = '#9cc0d2';
  ctx.font = '600 12px "SFMono-Regular", Menlo, monospace';
  ctx.fillText('PATIENT VITAL MONITOR — ECG LEAD II & SpO2 PLETHYSMOGRAPH', botBox.x + 12, botBox.y + 20);

  drawSeries(
    botBox.x + 8,
    botBox.y + 36,
    botBox.w - 16,
    102,
    hist.map((h) => h.ecg),
    -0.45,
    1.15,
    '#10b981',
    2.2
  );
  drawSeries(
    botBox.x + 8,
    botBox.y + 146,
    botBox.w - 16,
    90,
    hist.map((h) => h.pleth),
    -0.1,
    1.05,
    '#f59e0b',
    2.0
  );

  // 3. QNX 8.0 SCHED_FIFO Partition Deadline Latency Bars
  ctx.fillStyle = '#9cc0d2';
  ctx.font = '600 12px "SFMono-Regular", Menlo, monospace';
  ctx.fillText('QNX 8.0 PARTITION DEADLINE LATENCY', barBox.x + 12, barBox.y + 22);
  ctx.fillStyle = '#6b8fa3';
  ctx.font = '11px "SFMono-Regular", Menlo, monospace';
  ctx.fillText('Deterministic Safety Window < 250 µs', barBox.x + 12, barBox.y + 40);

  const partitions = tel.partitionLatencies;
  const rowStartY = barBox.y + 62;
  const rowGap = 86;
  const barW = barBox.w - 28;

  for (let i = 0; i < partitions.length; i++) {
    const p = partitions[i];
    const ry = rowStartY + i * rowGap;
    ctx.fillStyle = '#e2f1f5';
    ctx.font = '600 11px "SFMono-Regular", Menlo, monospace';
    ctx.fillText(`${p.name}`, barBox.x + 14, ry);

    ctx.fillStyle = '#7ea0b3';
    ctx.font = '10px "SFMono-Regular", Menlo, monospace';
    ctx.fillText(`${p.policy} · Prio ${p.priority} · Budget ${p.budgetUs} µs`, barBox.x + 14, ry + 15);

    const trackY = ry + 24;
    const trackH = 18;
    ctx.fillStyle = '#0c1b26';
    ctx.fillRect(barBox.x + 14, trackY, barW, trackH);

    // Reference max scale = max(budgetUs * 1.25, 320)
    const scaleMax = Math.max(p.budgetUs * 1.25, 320);
    const budgetX = barBox.x + 14 + (p.budgetUs / scaleMax) * barW;
    const fillW = Math.min(barW, (p.latencyUs / scaleMax) * barW);

    ctx.fillStyle = p.withinBudget ? (p.latencyUs > p.budgetUs * 0.75 ? '#f59e0b' : '#14e6c8') : '#f43f5e';
    ctx.fillRect(barBox.x + 14, trackY, fillW, trackH);

    // Budget marker line
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(budgetX, trackY - 3);
    ctx.lineTo(budgetX, trackY + trackH + 3);
    ctx.stroke();

    ctx.fillStyle = p.withinBudget ? '#a7f3d0' : '#fecdd3';
    ctx.font = '700 11px "SFMono-Regular", Menlo, monospace';
    ctx.fillText(`${p.latencyUs.toFixed(1)} µs`, barBox.x + 14, trackY + 34);
  }

  // Latch overlay banner on canvas if engaged
  if (tel.motorSafeLatch) {
    ctx.fillStyle = 'rgba(244, 63, 94, 0.22)';
    ctx.fillRect(topBox.x + 14, topBox.y + 42, 312, 26);
    ctx.strokeStyle = '#f43f5e';
    ctx.strokeRect(topBox.x + 14, topBox.y + 42, 312, 26);
    ctx.fillStyle = '#fecdd3';
    ctx.font = '700 11px "SFMono-Regular", Menlo, monospace';
    ctx.fillText('MOTOR_SAFE_LATCH ENGAGED — ZERO ENERGY', topBox.x + 24, topBox.y + 59);
  }
}

function setMode(mode) {
  const validModes = ['nominal', 'drift', 'jitter', 'interlock', 'recovery'];
  const normalized = validModes.includes(mode) ? mode : 'nominal';

  if (normalized === 'recovery') {
    // Execute verified 3-cycle safe-state recovery deterministically
    let lastStep = null;
    for (let i = 0; i < MEDPULSE_CONSTANTS.RECOVERY_MIN_CYCLES; i++) {
      lastStep = stepLiveSimulation('recovery');
    }
    appState.activeMode = 'nominal';
    if (lastStep) {
      updateDomFromTelemetry(lastStep.tel, lastStep.input, lastStep.hrBpm, lastStep.spo2Pct);
      appendLog('ok', 'Verified 3-cycle recovery (KEY=0x4D505158) unlocked MOTOR_SAFE_LATCH -> NOMINAL');
    }
  } else {
    appState.activeMode = normalized;
    const step = stepLiveSimulation(normalized);
    updateDomFromTelemetry(step.tel, step.input, step.hrBpm, step.spo2Pct);

    if (normalized === 'drift') {
      appendLog('warn', 'TMR isolated drifted transducer CH-B; running 2-of-3 degraded mode (85% ceiling)');
    } else if (normalized === 'jitter') {
      appendLog('danger', `Deadline jitter ${step.tel.measuredJitterUs.toFixed(1)} µs > 250 µs! Engaged MOTOR_SAFE_LATCH`);
    } else if (normalized === 'interlock') {
      appendLog('danger', `Occlusion interlock (${step.tel.tmr.votedValue.toFixed(1)} N / ${step.tel.measuredPressureKpa} kPa) latched MOTOR_SAFE_LATCH`);
    } else {
      appendLog('ok', 'Nominal QNX SCHED_FIFO operation active (3/3 TMR agreement)');
    }
  }

  document.querySelectorAll('.ctrl-btn[data-mode]').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.mode === appState.activeMode);
  });

  renderCanvas();
  return appState.latestTelemetry;
}

function refreshSelfTestPanel() {
  const res = verifySelfTestMatrix();
  document.getElementById('selfTestTranscript').textContent = res.transcript;
  return res;
}

function downloadComplianceReport() {
  const selfTest = verifySelfTestMatrix();
  const simSummary = {
    summary: {
      totalTicks: appState.totalTicks,
      finalMode: appState.latestTelemetry?.supervisorMode ?? 'NOMINAL',
      motorSafeLatch: appState.latestTelemetry?.motorSafeLatch ?? false,
      peakJitterUs: Number(appState.peakJitterUs.toFixed(2)),
      deadlineMisses: appState.deadlineMisses,
      deadlineCompliancePct: appState.totalTicks
        ? Number((((appState.totalTicks - appState.deadlineMisses) / appState.totalTicks) * 100).toFixed(2))
        : 100,
      latchEvents: appState.latchEvents
    }
  };
  const md = exportComplianceReport(simSummary, selfTest);
  const blob = new Blob([md], { type: 'text/markdown;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'medpulse-qnx-compliance-report.md';
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
  appendLog('ok', 'Exported MedPulse QNX compliance report (.md)');
}

function animationLoop(now) {
  const dt = now - appState.lastRafTime;
  appState.lastRafTime = now;
  appState.simAccumulatorMs += Math.min(dt, 100);

  if (appState.simAccumulatorMs >= 45) {
    appState.simAccumulatorMs = 0;
    const step = stepLiveSimulation();
    updateDomFromTelemetry(step.tel, step.input, step.hrBpm, step.spo2Pct);
  }

  renderCanvas();
  appState.frameCount += 1;
  requestAnimationFrame(animationLoop);
}

// Wire interactive controls
document.querySelectorAll('.ctrl-btn[data-mode]').forEach((btn) => {
  btn.addEventListener('click', () => setMode(btn.dataset.mode));
});

document.getElementById('btnToggleSelfTest').addEventListener('click', (e) => {
  const panel = document.getElementById('selfTestPanel');
  const hidden = panel.classList.toggle('hidden');
  e.currentTarget.setAttribute('aria-expanded', String(!hidden));
  if (!hidden) {
    refreshSelfTestPanel();
  }
});

document.getElementById('btnReRunSelfTest').addEventListener('click', () => {
  const res = refreshSelfTestPanel();
  appendLog('ok', `Verification matrix executed: ${res.passed}/${res.total} checks passed`);
});

document.getElementById('btnExportReport').addEventListener('click', downloadComplianceReport);

// Deterministic walkthrough API required for automated demos
window.__medpulseDemo = function (mode) {
  return setMode(mode);
};

// Bootstrap initial history so canvas starts populated cleanly
for (let i = 0; i < 48; i++) {
  stepLiveSimulation('nominal');
}
setMode('nominal');
refreshSelfTestPanel();
requestAnimationFrame(animationLoop);
