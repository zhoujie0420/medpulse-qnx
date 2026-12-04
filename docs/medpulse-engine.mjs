/**
 * MedPulse QNX 8.0 Safety Supervisor — Pure ESM Simulation & Verification Engine
 * Mirrors src/medpulse_qnx.c deterministic safety logic for offline/browser cockpit & Node verification.
 */

export const MEDPULSE_CONSTANTS = Object.freeze({
  SCHED_PRIORITY: 60,
  DEADLINE_BUDGET_US: 250.0,
  TICK_PERIOD_US: 1000.0,
  TMR_TOLERANCE_N: 0.85,
  SENSOR_MIN_N: 0.0,
  SENSOR_MAX_N: 30.0,
  OCCLUSION_FORCE_N: 18.0,
  OCCLUSION_PRESSURE_KPA: 120.0,
  OVER_TORQUE_NCM: 42.0,
  MAX_TORQUE_NCM: 45.0,
  MAX_TORQUE_SLEW_NCM: 6.5,
  MAX_INFUSION_MLH: 120.0,
  MAX_INFUSION_SLEW_MLH: 18.0,
  RECOVERY_VERIFY_KEY: 0x4d505158,
  RECOVERY_MIN_CYCLES: 3
});

export const QNX_MEDICAL_PARTITIONS = Object.freeze([
  Object.freeze({
    id: 'safety_supervisor',
    name: 'Safety Supervisor & Interlock',
    policy: 'SCHED_FIFO',
    priority: 60,
    budgetUs: 250,
    nominalLatencyUs: 28.4,
    cpuSharePct: 35,
    criticality: 'DAL-A / Class C'
  }),
  Object.freeze({
    id: 'tmr_sensor_voter',
    name: 'TMR Transducer Voter (3x)',
    policy: 'SCHED_FIFO',
    priority: 58,
    budgetUs: 180,
    nominalLatencyUs: 19.2,
    cpuSharePct: 20,
    criticality: 'DAL-A / Class C'
  }),
  Object.freeze({
    id: 'pid_actuator_loop',
    name: 'Robotic Wrist PID Loop',
    policy: 'SCHED_FIFO',
    priority: 55,
    budgetUs: 300,
    nominalLatencyUs: 41.8,
    cpuSharePct: 25,
    criticality: 'DAL-B / Class B'
  }),
  Object.freeze({
    id: 'infusion_pump_drv',
    name: 'Micro-Infusion Stepper Drv',
    policy: 'SCHED_FIFO',
    priority: 52,
    budgetUs: 350,
    nominalLatencyUs: 53.6,
    cpuSharePct: 12,
    criticality: 'DAL-B / Class B'
  }),
  Object.freeze({
    id: 'telemetry_ipc_bridge',
    name: 'Neutrino IPC Telemetry Bridge',
    policy: 'SCHED_RR',
    priority: 30,
    budgetUs: 1200,
    nominalLatencyUs: 162.0,
    cpuSharePct: 8,
    criticality: 'DAL-D / Class A'
  })
]);

export const FAULT_PRESETS = Object.freeze({
  nominal: Object.freeze({
    id: 'nominal',
    label: 'Nominal Operation',
    description: '3/3 TMR transducer agreement, bounded PID micro-infusion, sub-40us QNX SCHED_FIFO jitter.',
    forceSensors: Object.freeze({ chA: 5.4, chB: 5.43, chC: 5.37 }),
    targetForceN: 5.4,
    targetInfusionMlh: 42.0,
    measuredPressureKpa: 44.0,
    simulatedJitterUs: 29.4
  }),
  drift: Object.freeze({
    id: 'drift',
    label: 'Inject Sensor Drift',
    description: 'Transducer B drifts +7.4 N; TMR voter isolates faulty channel and runs at 85% conservative ceiling.',
    forceSensors: Object.freeze({ chA: 5.42, chB: 12.82, chC: 5.39 }),
    targetForceN: 5.4,
    targetInfusionMlh: 42.0,
    measuredPressureKpa: 46.5,
    simulatedJitterUs: 41.2
  }),
  jitter: Object.freeze({
    id: 'jitter',
    label: 'Inject Bus Jitter',
    description: 'CAN-FD / QNX IPC contention spikes latency to 294.7 us (>250 us budget), latching MOTOR_SAFE_LATCH.',
    forceSensors: Object.freeze({ chA: 5.4, chB: 5.42, chC: 5.38 }),
    targetForceN: 5.4,
    targetInfusionMlh: 42.0,
    measuredPressureKpa: 47.0,
    simulatedJitterUs: 294.7
  }),
  interlock: Object.freeze({
    id: 'interlock',
    label: 'Trigger Occlusion Interlock',
    description: 'Distal catheter occlusion & tissue over-force (19.6 N, 138 kPa) trips immediate MOTOR_SAFE_LATCH.',
    forceSensors: Object.freeze({ chA: 19.55, chB: 19.68, chC: 19.57 }),
    targetForceN: 5.4,
    targetInfusionMlh: 42.0,
    measuredPressureKpa: 138.0,
    simulatedJitterUs: 36.8
  }),
  recovery: Object.freeze({
    id: 'recovery',
    label: 'Safe-State Recovery',
    description: 'Verified operator key + 3 consecutive clean cycles (<250 us jitter, nominal TMR) unlock actuation.',
    forceSensors: Object.freeze({ chA: 5.38, chB: 5.41, chC: 5.39 }),
    targetForceN: 5.4,
    targetInfusionMlh: 42.0,
    measuredPressureKpa: 43.5,
    simulatedJitterUs: 26.2,
    recoveryKey: MEDPULSE_CONSTANTS.RECOVERY_VERIFY_KEY
  })
});

function clamp(val, lo, hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

function slewLimit(prev, target, maxStep) {
  const delta = target - prev;
  if (delta > maxStep) return prev + maxStep;
  if (delta < -maxStep) return prev - maxStep;
  return target;
}

function isValidReading(x) {
  return Number.isFinite(x) && x >= MEDPULSE_CONSTANTS.SENSOR_MIN_N && x <= MEDPULSE_CONSTANTS.SENSOR_MAX_N;
}

function normalizeSample(sample) {
  if (Array.isArray(sample)) {
    return { chA: Number(sample[0]), chB: Number(sample[1]), chC: Number(sample[2]) };
  }
  return {
    chA: Number(sample?.chA ?? sample?.ch_a ?? 0),
    chB: Number(sample?.chB ?? sample?.ch_b ?? 0),
    chC: Number(sample?.chC ?? sample?.ch_c ?? 0)
  };
}

/**
 * Triple Modular Redundancy (TMR) sensor voter across 3 surgical force transducers.
 * Detects nominal 3-of-3 agreement, isolates 1-channel drift, and trips fault on >=2-channel divergence.
 */
export function voteTmrSensors(sample, tolerance = MEDPULSE_CONSTANTS.TMR_TOLERANCE_N) {
  const { chA, chB, chC } = normalizeSample(sample);
  const va = isValidReading(chA);
  const vb = isValidReading(chB);
  const vc = isValidReading(chC);
  const validCount = (va ? 1 : 0) + (vb ? 1 : 0) + (vc ? 1 : 0);

  if (validCount < 2) {
    return {
      status: 'TMR_FAULT_MULTI_DIVERGENCE',
      votedValue: 0,
      isolatedChannel: -1,
      isolatedLabel: null,
      maxSpread: MEDPULSE_CONSTANTS.SENSOR_MAX_N,
      healthyChannels: validCount
    };
  }

  const dab = va && vb ? Math.abs(chA - chB) : Infinity;
  const dbc = vb && vc ? Math.abs(chB - chC) : Infinity;
  const dac = va && vc ? Math.abs(chA - chC) : Infinity;

  const abOk = dab <= tolerance;
  const bcOk = dbc <= tolerance;
  const acOk = dac <= tolerance;

  const finiteSpreads = [dab, dbc, dac].filter(Number.isFinite);
  const maxSpread = finiteSpreads.length ? Math.max(...finiteSpreads) : MEDPULSE_CONSTANTS.SENSOR_MAX_N;

  if (abOk && bcOk && acOk) {
    return {
      status: 'TMR_NOMINAL_3_OF_3',
      votedValue: (chA + chB + chC) / 3,
      isolatedChannel: -1,
      isolatedLabel: null,
      maxSpread,
      healthyChannels: 3
    };
  }

  const labels = ['CH-A', 'CH-B', 'CH-C'];

  if (abOk && !bcOk && !acOk) {
    return {
      status: 'TMR_DEGRADED_2_OF_3',
      votedValue: 0.5 * (chA + chB),
      isolatedChannel: 2,
      isolatedLabel: labels[2],
      maxSpread,
      healthyChannels: 2
    };
  }
  if (bcOk && !abOk && !acOk) {
    return {
      status: 'TMR_DEGRADED_2_OF_3',
      votedValue: 0.5 * (chB + chC),
      isolatedChannel: 0,
      isolatedLabel: labels[0],
      maxSpread,
      healthyChannels: 2
    };
  }
  if (acOk && !abOk && !bcOk) {
    return {
      status: 'TMR_DEGRADED_2_OF_3',
      votedValue: 0.5 * (chA + chC),
      isolatedChannel: 1,
      isolatedLabel: labels[1],
      maxSpread,
      healthyChannels: 2
    };
  }

  if ((abOk && bcOk) || (abOk && acOk) || (bcOk && acOk)) {
    if (dab <= dbc && dab <= dac) {
      return {
        status: 'TMR_DEGRADED_2_OF_3',
        votedValue: 0.5 * (chA + chB),
        isolatedChannel: 2,
        isolatedLabel: labels[2],
        maxSpread,
        healthyChannels: 2
      };
    }
    if (dbc <= dab && dbc <= dac) {
      return {
        status: 'TMR_DEGRADED_2_OF_3',
        votedValue: 0.5 * (chB + chC),
        isolatedChannel: 0,
        isolatedLabel: labels[0],
        maxSpread,
        healthyChannels: 2
      };
    }
    return {
      status: 'TMR_DEGRADED_2_OF_3',
      votedValue: 0.5 * (chA + chC),
      isolatedChannel: 1,
      isolatedLabel: labels[1],
      maxSpread,
      healthyChannels: 2
    };
  }

  return {
    status: 'TMR_FAULT_MULTI_DIVERGENCE',
    votedValue: 0,
    isolatedChannel: -1,
    isolatedLabel: null,
    maxSpread,
    healthyChannels: 0
  };
}

export function createSupervisorState() {
  return {
    supervisorMode: 'NOMINAL',
    motorSafeLatch: false,
    latchedFaults: [],
    recoveryStreak: 0,
    tickCount: 0,
    deadlineViolations: 0,
    peakJitterUs: 0,
    pid: {
      kp: 2.4,
      ki: 0.35,
      kd: 0.18,
      integral: 0,
      prevError: 0,
      lastTorqueNcm: 0,
      lastInfusionMlh: 0
    }
  };
}

/**
 * Executes one deterministic 1ms control cycle of the MedPulse QNX safety supervisor.
 * Pure state transition: returns telemetry and `state` for the next cycle.
 */
export function stepControlCycle(prevState, rawInput = {}) {
  const base = prevState || createSupervisorState();
  const state = {
    ...base,
    latchedFaults: [...base.latchedFaults],
    pid: { ...base.pid }
  };

  const input = {
    forceSensors: rawInput.forceSensors ?? FAULT_PRESETS.nominal.forceSensors,
    targetForceN: Number(rawInput.targetForceN ?? 5.4),
    targetInfusionMlh: Number(rawInput.targetInfusionMlh ?? 42.0),
    measuredPressureKpa: Number(rawInput.measuredPressureKpa ?? 44.0),
    simulatedJitterUs: Number(rawInput.simulatedJitterUs ?? 28.0),
    recoveryKey: rawInput.recoveryKey ?? null
  };

  state.tickCount += 1;
  const tmr = voteTmrSensors(input.forceSensors);

  const cycleFaults = [];
  if (tmr.status === 'TMR_DEGRADED_2_OF_3') {
    cycleFaults.push('FAULT_TMR_SINGLE_DRIFT');
  } else if (tmr.status === 'TMR_FAULT_MULTI_DIVERGENCE') {
    cycleFaults.push('FAULT_TMR_MULTI_DIVERGENCE');
  }

  const occlusionTriggered =
    tmr.status !== 'TMR_FAULT_MULTI_DIVERGENCE' &&
    (tmr.votedValue >= MEDPULSE_CONSTANTS.OCCLUSION_FORCE_N ||
      input.measuredPressureKpa >= MEDPULSE_CONSTANTS.OCCLUSION_PRESSURE_KPA);

  if (occlusionTriggered) {
    cycleFaults.push('FAULT_OCCLUSION_OVERTORQUE');
  }

  const measuredJitterUs = Math.max(0, input.simulatedJitterUs);
  if (measuredJitterUs > state.peakJitterUs) {
    state.peakJitterUs = measuredJitterUs;
  }

  const deadlineMet = measuredJitterUs < MEDPULSE_CONSTANTS.DEADLINE_BUDGET_US;
  if (!deadlineMet) {
    cycleFaults.push('FAULT_DEADLINE_JITTER');
    state.deadlineViolations += 1;
  }

  const criticalFaults = cycleFaults.filter(
    (f) =>
      f === 'FAULT_TMR_MULTI_DIVERGENCE' ||
      f === 'FAULT_OCCLUSION_OVERTORQUE' ||
      f === 'FAULT_DEADLINE_JITTER'
  );

  if (criticalFaults.length > 0) {
    state.motorSafeLatch = true;
    for (const fault of cycleFaults) {
      if (!state.latchedFaults.includes(fault)) {
        state.latchedFaults.push(fault);
      }
    }
    state.recoveryStreak = 0;
  }

  // Handle explicit recovery verification sequence when latched
  let recoveryAccepted = false;
  if (state.motorSafeLatch && input.recoveryKey !== null) {
    const keyValid = input.recoveryKey === MEDPULSE_CONSTANTS.RECOVERY_VERIFY_KEY;
    const hardwareClean =
      tmr.status === 'TMR_NOMINAL_3_OF_3' &&
      !occlusionTriggered &&
      deadlineMet;

    if (keyValid && hardwareClean) {
      state.recoveryStreak += 1;
      if (state.recoveryStreak >= MEDPULSE_CONSTANTS.RECOVERY_MIN_CYCLES) {
        state.motorSafeLatch = false;
        state.latchedFaults = [];
        state.supervisorMode = 'NOMINAL';
        recoveryAccepted = true;
      } else {
        state.supervisorMode = 'RECOVERY_VERIFY';
      }
    } else {
      state.recoveryStreak = 0;
      state.supervisorMode = 'MOTOR_SAFE_LATCH';
    }
  }

  let commandedTorqueNcm = 0;
  let commandedInfusionMlh = 0;

  if (state.motorSafeLatch) {
    if (state.supervisorMode !== 'RECOVERY_VERIFY') {
      state.supervisorMode = 'MOTOR_SAFE_LATCH';
    }
    state.pid.integral = 0;
    state.pid.prevError = 0;
    state.pid.lastTorqueNcm = 0;
    state.pid.lastInfusionMlh = 0;
  } else {
    const dtS = MEDPULSE_CONSTANTS.TICK_PERIOD_US / 1_000_000;
    const error = input.targetForceN - tmr.votedValue;
    state.pid.integral = clamp(state.pid.integral + error * dtS, -10.0, 10.0);
    const deriv = (error - state.pid.prevError) / dtS;
    state.pid.prevError = error;

    const rawTorque =
      input.targetForceN * 2.1 +
      state.pid.kp * error +
      state.pid.ki * state.pid.integral +
      state.pid.kd * clamp(deriv, -20.0, 20.0);

    const boundedTorque = clamp(
      rawTorque,
      0,
      Math.min(MEDPULSE_CONSTANTS.MAX_TORQUE_NCM, MEDPULSE_CONSTANTS.OVER_TORQUE_NCM)
    );
    commandedTorqueNcm = slewLimit(
      state.pid.lastTorqueNcm,
      boundedTorque,
      MEDPULSE_CONSTANTS.MAX_TORQUE_SLEW_NCM
    );

    let targetInf = clamp(input.targetInfusionMlh, 0, MEDPULSE_CONSTANTS.MAX_INFUSION_MLH);
    if (tmr.status === 'TMR_DEGRADED_2_OF_3') {
      targetInf *= 0.85;
      state.supervisorMode = 'DEGRADED_TMR';
    } else {
      state.supervisorMode = 'NOMINAL';
    }

    commandedInfusionMlh = slewLimit(
      state.pid.lastInfusionMlh,
      targetInf,
      MEDPULSE_CONSTANTS.MAX_INFUSION_SLEW_MLH
    );

    state.pid.lastTorqueNcm = commandedTorqueNcm;
    state.pid.lastInfusionMlh = commandedInfusionMlh;
  }

  const activeFaults = Array.from(new Set([...cycleFaults, ...state.latchedFaults]));

  const partitionLatencies = QNX_MEDICAL_PARTITIONS.map((p, idx) => {
    const scale = p.id === 'safety_supervisor'
      ? measuredJitterUs / 28.4
      : 1 + ((measuredJitterUs - 28.4) / 400) * (1 - idx * 0.12);
    const latencyUs = Math.max(8, Number((p.nominalLatencyUs * Math.max(0.75, scale)).toFixed(2)));
    return {
      id: p.id,
      name: p.name,
      priority: p.priority,
      policy: p.policy,
      budgetUs: p.budgetUs,
      latencyUs,
      withinBudget: latencyUs < p.budgetUs
    };
  });

  return {
    tick: state.tickCount,
    supervisorMode: state.supervisorMode,
    tmr,
    activeFaults,
    motorSafeLatch: state.motorSafeLatch,
    recoveryStreak: state.recoveryStreak,
    recoveryAccepted,
    commandedTorqueNcm: Number(commandedTorqueNcm.toFixed(3)),
    commandedInfusionMlh: Number(commandedInfusionMlh.toFixed(3)),
    measuredPressureKpa: Number(input.measuredPressureKpa.toFixed(2)),
    measuredJitterUs: Number(measuredJitterUs.toFixed(2)),
    deadlineMet,
    partitionLatencies,
    state
  };
}

/**
 * Runs a multi-cycle safety scenario (preset name, array of cycle inputs, or single input object).
 */
export function runSafetyCycle(inputsOrPreset = 'nominal', options = {}) {
  let stepInputs;
  if (typeof inputsOrPreset === 'string') {
    const preset = FAULT_PRESETS[inputsOrPreset] || FAULT_PRESETS.nominal;
    const count = options.cycles ?? (inputsOrPreset === 'recovery' ? 3 : 6);
    stepInputs = Array.from({ length: count }, () => ({ ...preset }));
  } else if (Array.isArray(inputsOrPreset)) {
    stepInputs = inputsOrPreset;
  } else {
    stepInputs = [inputsOrPreset];
  }

  let currentState = options.initialState || createSupervisorState();
  const frames = [];

  for (const rawIn of stepInputs) {
    const result = stepControlCycle(currentState, rawIn);
    currentState = result.state;
    frames.push(result);
  }

  const last = frames[frames.length - 1] || null;
  const deadlineMisses = frames.filter((f) => !f.deadlineMet).length;
  const peakJitterUs = frames.reduce((acc, f) => Math.max(acc, f.measuredJitterUs), 0);
  const latchEvents = frames.filter((f) => f.motorSafeLatch).length;

  return {
    frames,
    finalState: currentState,
    summary: {
      totalTicks: frames.length,
      finalMode: last ? last.supervisorMode : 'NOMINAL',
      motorSafeLatch: last ? last.motorSafeLatch : false,
      peakJitterUs: Number(peakJitterUs.toFixed(2)),
      deadlineMisses,
      deadlineCompliancePct: frames.length
        ? Number((((frames.length - deadlineMisses) / frames.length) * 100).toFixed(2))
        : 100,
      latchEvents
    }
  };
}

/**
 * Executes the deterministic 7-case verification matrix mirroring src/medpulse_qnx.c --self-test.
 */
export function verifySelfTestMatrix() {
  const checks = [];

  // 1. TMR 3-of-3 agreement
  const v1 = voteTmrSensors({ chA: 6.0, chB: 6.1, chC: 5.95 });
  checks.push({
    id: 'tmr-nominal-3-of-3',
    name: 'TMR 3-of-3 Sensor Agreement',
    passed: v1.status === 'TMR_NOMINAL_3_OF_3' && v1.isolatedChannel === -1 && Math.abs(v1.votedValue - 6.0167) < 0.01,
    detail: `${v1.status} (voted=${v1.votedValue.toFixed(3)} N)`
  });

  // 2. TMR 1-sensor drift isolation
  const v2 = voteTmrSensors({ chA: 6.2, chB: 14.5, chC: 6.15 });
  checks.push({
    id: 'tmr-single-drift',
    name: 'TMR Single-Channel Drift Isolation',
    passed: v2.status === 'TMR_DEGRADED_2_OF_3' && v2.isolatedChannel === 1 && Math.abs(v2.votedValue - 6.175) < 0.01,
    detail: `Isolated ${v2.isolatedLabel} (voted=${v2.votedValue.toFixed(3)} N)`
  });

  // 3. TMR multi-channel divergence fault
  const v3 = voteTmrSensors({ chA: 2.0, chB: 8.5, chC: 15.2 });
  checks.push({
    id: 'tmr-multi-divergence',
    name: 'TMR Multi-Channel Divergence Fault',
    passed: v3.status === 'TMR_FAULT_MULTI_DIVERGENCE',
    detail: `${v3.status} (spread=${v3.maxSpread.toFixed(2)} N)`
  });

  // 4. Bounded PID actuation & slew limiting
  const s4 = stepControlCycle(createSupervisorState(), {
    forceSensors: { chA: 0, chB: 0, chC: 0 },
    targetForceN: 25.0,
    targetInfusionMlh: 120.0,
    measuredPressureKpa: 40.0,
    simulatedJitterUs: 32.0
  });
  checks.push({
    id: 'pid-slew-bounds',
    name: 'PID Actuation Bounds & Slew Limiting',
    passed:
      !s4.motorSafeLatch &&
      s4.commandedTorqueNcm > 0 &&
      s4.commandedTorqueNcm <= MEDPULSE_CONSTANTS.MAX_TORQUE_SLEW_NCM + 1e-6 &&
      s4.commandedInfusionMlh <= MEDPULSE_CONSTANTS.MAX_INFUSION_SLEW_MLH + 1e-6,
    detail: `torque=${s4.commandedTorqueNcm} N*cm, flow=${s4.commandedInfusionMlh} mL/h`
  });

  // 5. Deadline jitter watchdog trip (>= 250 us)
  const s5 = stepControlCycle(createSupervisorState(), FAULT_PRESETS.jitter);
  checks.push({
    id: 'deadline-jitter-watchdog',
    name: 'Deadline Jitter Watchdog (<250us)',
    passed:
      !s5.deadlineMet &&
      s5.motorSafeLatch &&
      s5.activeFaults.includes('FAULT_DEADLINE_JITTER') &&
      s5.commandedTorqueNcm === 0 &&
      s5.commandedInfusionMlh === 0,
    detail: `${s5.measuredJitterUs} us overrun latched MOTOR_SAFE_LATCH`
  });

  // 6. Occlusion interlock latch persistence
  const occ1 = stepControlCycle(createSupervisorState(), FAULT_PRESETS.interlock);
  const occ2 = stepControlCycle(occ1.state, FAULT_PRESETS.nominal);
  checks.push({
    id: 'occlusion-latch-persistence',
    name: 'Occlusion Interlock Latch Persistence',
    passed:
      occ1.motorSafeLatch &&
      occ2.motorSafeLatch &&
      occ2.supervisorMode === 'MOTOR_SAFE_LATCH' &&
      occ2.commandedTorqueNcm === 0 &&
      occ2.commandedInfusionMlh === 0,
    detail: 'Zero-energy latch persisted after transient occlusion cleared'
  });

  // 7. Explicit safe-state recovery verification
  const badKey = stepControlCycle(occ2.state, {
    ...FAULT_PRESETS.nominal,
    recoveryKey: 0xdeadbeef
  });
  const recRun = runSafetyCycle('recovery', { initialState: badKey.state, cycles: 3 });
  const recLast = recRun.frames[recRun.frames.length - 1];
  checks.push({
    id: 'safe-recovery-verification',
    name: 'Explicit Safe-State Recovery Verification',
    passed:
      badKey.motorSafeLatch &&
      !recLast.motorSafeLatch &&
      recLast.supervisorMode === 'NOMINAL' &&
      recLast.commandedTorqueNcm > 0,
    detail: 'Invalid key rejected; 3 clean verified cycles restored NOMINAL'
  });

  const passed = checks.filter((c) => c.passed).length;
  const lines = [
    '=== MedPulse QNX 8.0 Safety Supervisor Verification ===',
    `Target: QNX SCHED_FIFO Prio ${MEDPULSE_CONSTANTS.SCHED_PRIORITY} | Deadline Budget < ${MEDPULSE_CONSTANTS.DEADLINE_BUDGET_US} us`,
    '--------------------------------------------------------------------------',
    ...checks.map(
      (c) => `[${c.passed ? 'PASS' : 'FAIL'}] ${c.name.padEnd(44, ' ')} | ${c.detail}`
    ),
    '--------------------------------------------------------------------------',
    `Summary: ${passed}/${checks.length} verification checks passed.`
  ];

  return {
    passed,
    total: checks.length,
    allPassed: passed === checks.length,
    checks,
    transcript: lines.join('\n')
  };
}

/**
 * Generates an audit-ready Markdown safety & RTOS compliance report.
 */
export function exportComplianceReport(runResult, selfTestResult = verifySelfTestMatrix()) {
  const summary = runResult?.summary ?? {
    totalTicks: 0,
    finalMode: 'NOMINAL',
    motorSafeLatch: false,
    peakJitterUs: 0,
    deadlineMisses: 0,
    deadlineCompliancePct: 100,
    latchEvents: 0
  };

  const partitionRows = QNX_MEDICAL_PARTITIONS.map(
    (p) =>
      `| ${p.name} | \`${p.policy}\` | ${p.priority} | ${p.budgetUs} us | ${p.nominalLatencyUs} us | ${p.criticality} |`
  ).join('\n');

  const checkRows = selfTestResult.checks
    .map((c) => `| ${c.passed ? 'PASS' : 'FAIL'} | ${c.name} | ${c.detail} |`)
    .join('\n');

  return [
    '# MedPulse QNX 8.0 Safety & RTOS Compliance Report',
    '',
    `- **Platform Target**: QNX 8.0 Neutrino RTOS (\`SCHED_FIFO\` Priority ${MEDPULSE_CONSTANTS.SCHED_PRIORITY})`,
    `- **Deterministic Control Budget**: < ${MEDPULSE_CONSTANTS.DEADLINE_BUDGET_US} us`,
    `- **Final Supervisor Mode**: \`${summary.finalMode}\``,
    `- **Motor Safe Latch Engaged**: \`${summary.motorSafeLatch}\``,
    `- **Cycles Evaluated**: ${summary.totalTicks}`,
    `- **Peak Measured Jitter**: ${summary.peakJitterUs} us`,
    `- **Deadline Compliance**: ${summary.deadlineCompliancePct}% (${summary.deadlineMisses} misses)`,
    '',
    '## QNX Adaptive Partitioning & Scheduling Matrix',
    '',
    '| Partition | Policy | Priority | Budget | Nominal Latency | Safety Criticality |',
    '| --- | --- | ---: | ---: | ---: | --- |',
    partitionRows,
    '',
    `## Verification Self-Test Matrix (${selfTestResult.passed}/${selfTestResult.total} Passed)`,
    '',
    '| Status | Verification Case | Observed Result |',
    '| --- | --- | --- |',
    checkRows,
    ''
  ].join('\n');
}
