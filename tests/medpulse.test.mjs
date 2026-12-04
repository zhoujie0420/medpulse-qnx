import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  MEDPULSE_CONSTANTS,
  QNX_MEDICAL_PARTITIONS,
  FAULT_PRESETS,
  voteTmrSensors,
  createSupervisorState,
  stepControlCycle,
  runSafetyCycle,
  verifySelfTestMatrix,
  exportComplianceReport
} from '../src/medpulse-engine.mjs';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const rootDir = path.resolve(__dirname, '..');

test('Suite 1: TMR voting handles agreement, single-channel drift isolation, and multi-channel divergence', () => {
  const nominal = voteTmrSensors({ chA: 5.4, chB: 5.45, chC: 5.36 });
  assert.equal(nominal.status, 'TMR_NOMINAL_3_OF_3');
  assert.equal(nominal.isolatedChannel, -1);
  assert.equal(nominal.healthyChannels, 3);
  assert.ok(Math.abs(nominal.votedValue - 5.4033) < 0.01);

  const singleDrift = voteTmrSensors({ chA: 5.4, chB: 13.8, chC: 5.44 });
  assert.equal(singleDrift.status, 'TMR_DEGRADED_2_OF_3');
  assert.equal(singleDrift.isolatedChannel, 1);
  assert.equal(singleDrift.isolatedLabel, 'CH-B');
  assert.ok(Math.abs(singleDrift.votedValue - 5.42) < 0.01);

  const multiFault = voteTmrSensors({ chA: 1.5, chB: 7.9, chC: 14.3 });
  assert.equal(multiFault.status, 'TMR_FAULT_MULTI_DIVERGENCE');
  assert.equal(multiFault.healthyChannels, 0);

  const cycleDrift = stepControlCycle(createSupervisorState(), FAULT_PRESETS.drift);
  assert.equal(cycleDrift.supervisorMode, 'DEGRADED_TMR');
  assert.equal(cycleDrift.motorSafeLatch, false);
  assert.ok(cycleDrift.activeFaults.includes('FAULT_TMR_SINGLE_DRIFT'));
});

test('Suite 2: Occlusion interlock latches zero-energy safe state and requires verified 3-cycle recovery', () => {
  const occStep = stepControlCycle(createSupervisorState(), FAULT_PRESETS.interlock);
  assert.equal(occStep.motorSafeLatch, true);
  assert.equal(occStep.supervisorMode, 'MOTOR_SAFE_LATCH');
  assert.equal(occStep.commandedTorqueNcm, 0);
  assert.equal(occStep.commandedInfusionMlh, 0);
  assert.ok(occStep.activeFaults.includes('FAULT_OCCLUSION_OVERTORQUE'));

  // Transient fault removal alone must NOT release MOTOR_SAFE_LATCH
  const stillLatched = stepControlCycle(occStep.state, FAULT_PRESETS.nominal);
  assert.equal(stillLatched.motorSafeLatch, true);
  assert.equal(stillLatched.commandedTorqueNcm, 0);
  assert.equal(stillLatched.commandedInfusionMlh, 0);

  // Wrong recovery key must be rejected
  const badReset = stepControlCycle(stillLatched.state, {
    ...FAULT_PRESETS.nominal,
    recoveryKey: 0x12345678
  });
  assert.equal(badReset.motorSafeLatch, true);
  assert.equal(badReset.recoveryStreak, 0);

  // Recovery attempted while occlusion still present must fail
  const dirtyReset = stepControlCycle(badReset.state, {
    ...FAULT_PRESETS.interlock,
    recoveryKey: MEDPULSE_CONSTANTS.RECOVERY_VERIFY_KEY
  });
  assert.equal(dirtyReset.motorSafeLatch, true);

  // 3 consecutive clean verified cycles unlock actuation
  const r1 = stepControlCycle(dirtyReset.state, FAULT_PRESETS.recovery);
  assert.equal(r1.supervisorMode, 'RECOVERY_VERIFY');
  assert.equal(r1.motorSafeLatch, true);

  const r2 = stepControlCycle(r1.state, FAULT_PRESETS.recovery);
  assert.equal(r2.supervisorMode, 'RECOVERY_VERIFY');
  assert.equal(r2.motorSafeLatch, true);

  const r3 = stepControlCycle(r2.state, FAULT_PRESETS.recovery);
  assert.equal(r3.supervisorMode, 'NOMINAL');
  assert.equal(r3.motorSafeLatch, false);
  assert.equal(r3.recoveryAccepted, true);
  assert.ok(r3.commandedTorqueNcm > 0);
});

test('Suite 3: Deadline jitter budget (<250us) on QNX SCHED_FIFO priority 60 partition isolates timing faults', () => {
  const safetyPartition = QNX_MEDICAL_PARTITIONS.find((p) => p.id === 'safety_supervisor');
  assert.ok(safetyPartition);
  assert.equal(safetyPartition.policy, 'SCHED_FIFO');
  assert.equal(safetyPartition.priority, 60);
  assert.equal(safetyPartition.budgetUs, 250);

  const run = runSafetyCycle([
    FAULT_PRESETS.nominal,
    FAULT_PRESETS.nominal,
    FAULT_PRESETS.jitter,
    FAULT_PRESETS.nominal
  ]);

  assert.equal(run.frames.length, 4);
  assert.equal(run.frames[0].deadlineMet, true);
  assert.equal(run.frames[2].deadlineMet, false);
  assert.equal(run.frames[2].motorSafeLatch, true);
  assert.ok(run.frames[2].activeFaults.includes('FAULT_DEADLINE_JITTER'));
  assert.equal(run.frames[3].motorSafeLatch, true);
  assert.equal(run.summary.deadlineMisses, 1);
  assert.equal(run.summary.deadlineCompliancePct, 75);
});

test('Suite 4: Self-test matrix and Markdown compliance report generation', () => {
  const matrix = verifySelfTestMatrix();
  assert.equal(matrix.allPassed, true);
  assert.equal(matrix.passed, 7);
  assert.equal(matrix.total, 7);
  assert.match(matrix.transcript, /7\/7 verification checks passed/);

  const sim = runSafetyCycle('nominal', { cycles: 5 });
  const md = exportComplianceReport(sim, matrix);

  assert.match(md, /# MedPulse QNX 8\.0 Safety & RTOS Compliance Report/);
  assert.match(md, /SCHED_FIFO/);
  assert.match(md, /< 250 us/);
  assert.match(md, /Verification Self-Test Matrix \(7\/7 Passed\)/);
  assert.match(md, /TMR Single-Channel Drift Isolation/);
});

test('Suite 5: src/medpulse-engine.mjs and docs/medpulse-engine.mjs are byte-for-byte identical', () => {
  const srcBytes = fs.readFileSync(path.join(rootDir, 'src', 'medpulse-engine.mjs'));
  const docsBytes = fs.readFileSync(path.join(rootDir, 'docs', 'medpulse-engine.mjs'));
  assert.equal(Buffer.compare(srcBytes, docsBytes), 0);
});
