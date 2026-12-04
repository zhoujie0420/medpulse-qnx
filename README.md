# MedPulse QNX

**Deterministic Surgical Robotics & Micro-Infusion Safety Supervisor for QNX 8.0 Neutrino RTOS**

Built for the **QNX Global Hackathon** — Track: **Robotics & Medical**.

---

## Overview

MedPulse QNX is a safety-critical supervisor designed for minimally invasive surgical actuators and precision micro-infusion pumps. It enforces deterministic real-time execution on **QNX 8.0 Neutrino (`SCHED_FIFO` Priority 60, `< 250 µs` jitter budget)**, isolates faulty transducers via **Triple Modular Redundancy (TMR)**, clamps actuator slew rates with a **bounded anti-windup PID loop**, and latches a hardware zero-energy state (`MOTOR_SAFE_LATCH`) on occlusion, over-torque, multi-sensor divergence, or deadline overrun—requiring explicit multi-cycle recovery key verification (`0x4D505158`) before resuming motion.

---

## Architecture

```
+-------------------------------------------------------------------------+
|               3x Surgical Force / Pressure Transducers                  |
|                    [ CH-A ]      [ CH-B ]      [ CH-C ]                 |
+------------------------+-------------+-------------+--------------------+
                         |             |             |
                         v             v             v
+-------------------------------------------------------------------------+
|  QNX 8.0 Neutrino IPC Server (ChannelCreate / MsgReceive / MsgReply)    |
|  SCHED_FIFO Priority 60  |  ClockCycles() / timer_create  |  < 250 us   |
|                                                                         |
|  1. TMR Voter (medpulse_vote_tmr)                                       |
|     - 3/3 agreement -> TMR_NOMINAL_3_OF_3                               |
|     - 1-channel drift -> Isolate outlier, 85% conservative ceiling      |
|     - >=2-channel divergence -> Trip FAULT_TMR_MULTI_DIVERGENCE         |
|                                                                         |
|  2. Deadline Jitter & Occlusion Watchdog                                |
|     - Jitter >= 250 us -> FAULT_DEADLINE_JITTER                         |
|     - Force >= 18.0 N or Pressure >= 120 kPa -> FAULT_OCCLUSION         |
|                                                                         |
|  3. Hardware Safety Interlock (MOTOR_SAFE_LATCH)                        |
|     - Forces 0.0 N*cm torque & 0.0 mL/h infusion immediately            |
|     - Persists after transient fault clears                             |
|     - Unlocks only after KEY=0x4D505158 + 3 consecutive clean cycles    |
|                                                                         |
|  4. Bounded Anti-Windup PID & Slew-Rate Limiter                         |
|     - Torque <= 42.0 N*cm (slew <= 6.5 N*cm/tick)                       |
|     - Infusion <= 120.0 mL/h (slew <= 18.0 mL/h/tick)                   |
+-------------------------------------------------------------------------+
                         |
                         v
+-------------------------------------------------------------------------+
|  Offline HTML5 Canvas Cockpit (docs/index.html)                         |
|  - Live 60 FPS Torque, Flow, ECG Lead II, SpO2 & QNX Partition Bars     |
|  - Fault Injection, C11/ESM --self-test Transcript, Compliance Export   |
+-------------------------------------------------------------------------+
```

---

## QNX 8.0 SDP / Neutrino RTOS Design Notes

- **Native QNX 8.0 Path (`#ifdef __QNXNTO__`)**:
  - Uses `SchedSet(0, 0, SCHED_FIFO, &sp)` at priority `60` for the primary safety supervisor thread.
  - Uses `ChannelCreate(_NTO_CHF_FIXED_PRIORITY)`, `MsgReceive()`, and `MsgReply()` for deterministic zero-allocation request/reply IPC telemetry frames (`medpulse_ipc_request_t` / `medpulse_ipc_reply_t`).
  - Uses `ClockCycles()` scaled by `SYSPAGE_ENTRY(qtime)->cycles_per_sec` and `timer_create(CLOCK_MONOTONIC, ...)` for sub-microsecond deadline monitoring.
- **Portable POSIX Host Verification (`#ifndef __QNXNTO__`)**:
  - Uses `clock_gettime(CLOCK_MONOTONIC, ...)` under strict `-std=c11 -Wall -Wextra` so the exact same safety supervisor logic compiles and passes deterministic self-tests on macOS and Linux hosts without QNX SDP installed.

---

## Build & Verification

### 1. C11 Safety Supervisor (Host POSIX)

```bash
mkdir -p build
cc -std=c11 -O2 -Wall -Wextra src/medpulse_qnx.c -lm -o build/medpulse_qnx
./build/medpulse_qnx --self-test
./build/medpulse_qnx --simulate-json
```

Or via `Makefile`:

```bash
make test
```

### 2. QNX 8.0 SDP Native Cross-Compile (`x86_64`)

Inside a sourced QNX 8.0 SDP environment (`qnxsdp-env.sh`):

```bash
make qnx
```

This invokes `qcc -Vgcc_ntox86_64 -std=c11 -O2 -Wall -Wextra src/medpulse_qnx.c -lm -o build/medpulse_qnx`.

### 3. Pure ESM Engine & `node:test` Verification (Zero Dependencies)

```bash
node --check docs/app.js
node --check docs/medpulse-engine.mjs
node --check src/medpulse-engine.mjs
npm test
```

---

## Interactive Web Cockpit (`docs/`)

Open `docs/index.html` over any static HTTP server (e.g., `npx serve docs` or `python3 -m http.server -d docs 8080`, or GitHub Pages from `/docs`):

- **60 FPS HTML5 `<canvas>`**: Surgical actuator torque curve, micro-infusion flow rate, synthesized ECG Lead II & SpO2 plethysmograph trace, and live QNX `SCHED_FIFO` partition deadline latency bars.
- **Interactive Controls**: `Nominal Operation`, `Inject Sensor Drift`, `Inject Bus Jitter`, `Trigger Occlusion Interlock`, `Safe-State Recovery`, toggleable C11/ESM `--self-test` transcript, and one-click Compliance Report `.md` download.
- **Deterministic Demo Hook**: `window.__medpulseDemo(mode)` supports `'nominal'`, `'drift'`, `'jitter'`, `'interlock'`, and `'recovery'`.

---

## License

MIT — see [LICENSE](LICENSE).
