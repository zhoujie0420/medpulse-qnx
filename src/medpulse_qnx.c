#ifndef __QNXNTO__
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#endif

#include "medpulse_qnx.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef __QNXNTO__
#include <errno.h>
#include <sched.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <time.h>
#else
#include <time.h>
#endif

static double clamp_double(double val, double lo, double hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static double slew_limit(double prev, double target, double max_step) {
    double delta = target - prev;
    if (delta > max_step) {
        return prev + max_step;
    }
    if (delta < -max_step) {
        return prev - max_step;
    }
    return target;
}

static bool is_valid_reading(double x) {
    return isfinite(x) && x >= MEDPULSE_SENSOR_MIN_N && x <= MEDPULSE_SENSOR_MAX_N;
}

static uint64_t monotonic_timestamp_ns(void) {
#ifdef __QNXNTO__
    uint64_t cycles = ClockCycles();
    uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    if (cps == 0) {
        return 0;
    }
    return (cycles * 1000000000ULL) / cps;
#else
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
#endif
}

void medpulse_init(medpulse_supervisor_t *sup) {
    if (!sup) {
        return;
    }
    memset(sup, 0, sizeof(*sup));
    sup->state = SUPERVISOR_STATE_NOMINAL;
    sup->pid.kp = 2.4;
    sup->pid.ki = 0.35;
    sup->pid.kd = 0.18;
    sup->motor_safe_latch = false;
    sup->qnx_priority = MEDPULSE_SCHED_PRIORITY;
}

medpulse_tmr_vote_t medpulse_vote_tmr(medpulse_tmr_sample_t sample) {
    medpulse_tmr_vote_t res;
    memset(&res, 0, sizeof(res));
    res.isolated_channel = -1;

    bool va = is_valid_reading(sample.ch_a);
    bool vb = is_valid_reading(sample.ch_b);
    bool vc = is_valid_reading(sample.ch_c);
    int valid_count = (va ? 1 : 0) + (vb ? 1 : 0) + (vc ? 1 : 0);

    if (valid_count < 2) {
        res.status = TMR_STATUS_MULTI_DIVERGENCE;
        res.voted_value = 0.0;
        res.max_spread = MEDPULSE_SENSOR_MAX_N;
        return res;
    }

    double dab = (va && vb) ? fabs(sample.ch_a - sample.ch_b) : INFINITY;
    double dbc = (vb && vc) ? fabs(sample.ch_b - sample.ch_c) : INFINITY;
    double dac = (va && vc) ? fabs(sample.ch_a - sample.ch_c) : INFINITY;

    bool ab_ok = dab <= MEDPULSE_TMR_TOLERANCE_N;
    bool bc_ok = dbc <= MEDPULSE_TMR_TOLERANCE_N;
    bool ac_ok = dac <= MEDPULSE_TMR_TOLERANCE_N;

    double max_finite = 0.0;
    if (isfinite(dab) && dab > max_finite) max_finite = dab;
    if (isfinite(dbc) && dbc > max_finite) max_finite = dbc;
    if (isfinite(dac) && dac > max_finite) max_finite = dac;
    res.max_spread = max_finite;

    if (ab_ok && bc_ok && ac_ok) {
        res.status = TMR_STATUS_NOMINAL;
        res.voted_value = (sample.ch_a + sample.ch_b + sample.ch_c) / 3.0;
        res.isolated_channel = -1;
        return res;
    }

    /* Single-channel drift isolation when exactly one pair agrees */
    if (ab_ok && !bc_ok && !ac_ok) {
        res.status = TMR_STATUS_SINGLE_DRIFT;
        res.voted_value = 0.5 * (sample.ch_a + sample.ch_b);
        res.isolated_channel = 2; /* C drifted */
        return res;
    }
    if (bc_ok && !ab_ok && !ac_ok) {
        res.status = TMR_STATUS_SINGLE_DRIFT;
        res.voted_value = 0.5 * (sample.ch_b + sample.ch_c);
        res.isolated_channel = 0; /* A drifted */
        return res;
    }
    if (ac_ok && !ab_ok && !bc_ok) {
        res.status = TMR_STATUS_SINGLE_DRIFT;
        res.voted_value = 0.5 * (sample.ch_a + sample.ch_c);
        res.isolated_channel = 1; /* B drifted */
        return res;
    }

    /* Two pairs agree -> isolate the single outlier opposite the tightest pair */
    if ((ab_ok && bc_ok) || (ab_ok && ac_ok) || (bc_ok && ac_ok)) {
        res.status = TMR_STATUS_SINGLE_DRIFT;
        if (dab <= dbc && dab <= dac) {
            res.voted_value = 0.5 * (sample.ch_a + sample.ch_b);
            res.isolated_channel = 2;
        } else if (dbc <= dab && dbc <= dac) {
            res.voted_value = 0.5 * (sample.ch_b + sample.ch_c);
            res.isolated_channel = 0;
        } else {
            res.voted_value = 0.5 * (sample.ch_a + sample.ch_c);
            res.isolated_channel = 1;
        }
        return res;
    }

    res.status = TMR_STATUS_MULTI_DIVERGENCE;
    res.voted_value = 0.0;
    res.isolated_channel = -1;
    return res;
}

medpulse_cycle_output_t medpulse_step_cycle(
    medpulse_supervisor_t *sup,
    const medpulse_cycle_input_t *input
) {
    uint64_t t_start = monotonic_timestamp_ns();
    medpulse_cycle_output_t out;
    memset(&out, 0, sizeof(out));

    if (!sup || !input) {
        out.state = SUPERVISOR_STATE_SAFE_LATCH;
        out.motor_safe_latch = true;
        return out;
    }

    sup->tick_count += 1;
    out.tick = sup->tick_count;

    /* 1. Triple Modular Redundancy (TMR) Sensor Vote */
    medpulse_tmr_vote_t tmr = medpulse_vote_tmr(input->force_sensors_n);
    out.tmr = tmr;

    uint32_t faults = FAULT_NONE;
    if (tmr.status == TMR_STATUS_SINGLE_DRIFT) {
        faults |= FAULT_TMR_SINGLE_DRIFT;
    } else if (tmr.status == TMR_STATUS_MULTI_DIVERGENCE) {
        faults |= FAULT_TMR_MULTI_DIVERGENCE;
    }

    /* 2. Occlusion / Over-Torque Interlock Check */
    if (tmr.status != TMR_STATUS_MULTI_DIVERGENCE &&
        (tmr.voted_value >= MEDPULSE_OCCLUSION_FORCE_N ||
         input->measured_pressure_kpa >= 120.0)) {
        faults |= FAULT_OCCLUSION_OVERTORQUE;
    }

    /* 3. Real-Time Deadline Jitter Check (< 250 us on QNX SCHED_FIFO prio 60) */
    uint64_t t_end = monotonic_timestamp_ns();
    double measured_us = (input->simulated_jitter_us >= 0.0)
        ? input->simulated_jitter_us
        : (double)(t_end >= t_start ? (t_end - t_start) : 0ULL) / 1000.0;

    if (measured_us > sup->peak_jitter_us) {
        sup->peak_jitter_us = measured_us;
    }
    out.measured_jitter_us = measured_us;
    out.deadline_met = measured_us < MEDPULSE_DEADLINE_BUDGET_US;

    if (!out.deadline_met) {
        faults |= FAULT_DEADLINE_JITTER;
        sup->deadline_violations += 1;
    }

    /* 4. Latch Safety Interlock on Critical Faults */
    if ((faults & (FAULT_TMR_MULTI_DIVERGENCE | FAULT_OCCLUSION_OVERTORQUE | FAULT_DEADLINE_JITTER)) != 0U) {
        sup->motor_safe_latch = true;
        sup->latched_faults |= faults;
        sup->recovery_streak = 0;
    }

    out.active_faults = faults | sup->latched_faults;
    out.motor_safe_latch = sup->motor_safe_latch;

    /* 5. Bounded PID Micro-Infusion & Surgical Actuator Output (Zero if Latched) */
    if (sup->motor_safe_latch) {
        sup->state = SUPERVISOR_STATE_SAFE_LATCH;
        sup->pid.integral = 0.0;
        sup->pid.prev_error = 0.0;
        sup->pid.last_torque_ncm = 0.0;
        sup->pid.last_infusion_mlh = 0.0;
        out.commanded_torque_ncm = 0.0;
        out.commanded_infusion_mlh = 0.0;
    } else {
        double dt_s = MEDPULSE_TICK_PERIOD_US / 1000000.0;
        double error = input->target_force_n - tmr.voted_value;
        sup->pid.integral = clamp_double(sup->pid.integral + error * dt_s, -10.0, 10.0);
        double deriv = (error - sup->pid.prev_error) / dt_s;
        sup->pid.prev_error = error;

        /* Convert force setpoint + PID correction into bounded actuator torque (N*cm) */
        double raw_torque = input->target_force_n * 2.1 +
                            sup->pid.kp * error +
                            sup->pid.ki * sup->pid.integral +
                            sup->pid.kd * clamp_double(deriv, -20.0, 20.0);
        double clamped_torque = clamp_double(raw_torque, 0.0, MEDPULSE_MAX_TORQUE_NCM);
        if (clamped_torque > MEDPULSE_OVER_TORQUE_NCM) {
            clamped_torque = MEDPULSE_OVER_TORQUE_NCM;
        }
        double torque_cmd = slew_limit(sup->pid.last_torque_ncm, clamped_torque, MEDPULSE_MAX_TORQUE_SLEW_NCM);

        double target_inf = clamp_double(input->target_infusion_mlh, 0.0, MEDPULSE_MAX_INFUSION_MLH);
        if (tmr.status == TMR_STATUS_SINGLE_DRIFT) {
            /* Conservative 85% ceiling while running on degraded 2-of-3 TMR pair */
            target_inf *= 0.85;
            sup->state = SUPERVISOR_STATE_DEGRADED_TMR;
        } else {
            sup->state = SUPERVISOR_STATE_NOMINAL;
        }
        double infusion_cmd = slew_limit(sup->pid.last_infusion_mlh, target_inf, MEDPULSE_MAX_INFUSION_SLEW_MLH);

        sup->pid.last_torque_ncm = torque_cmd;
        sup->pid.last_infusion_mlh = infusion_cmd;
        out.commanded_torque_ncm = torque_cmd;
        out.commanded_infusion_mlh = infusion_cmd;
    }

    out.state = sup->state;
    out.recovery_streak = sup->recovery_streak;
    return out;
}

bool medpulse_attempt_recovery(
    medpulse_supervisor_t *sup,
    uint32_t verification_key,
    const medpulse_cycle_input_t *clean_sample,
    medpulse_cycle_output_t *out_telemetry
) {
    if (!sup || !clean_sample) {
        return false;
    }
    if (verification_key != MEDPULSE_RECOVERY_VERIFY_KEY) {
        return false;
    }

    medpulse_tmr_vote_t tmr = medpulse_vote_tmr(clean_sample->force_sensors_n);
    double jitter_us = (clean_sample->simulated_jitter_us >= 0.0) ? clean_sample->simulated_jitter_us : 12.0;

    bool hardware_clear =
        (tmr.status == TMR_STATUS_NOMINAL) &&
        (tmr.voted_value < MEDPULSE_OCCLUSION_FORCE_N) &&
        (clean_sample->measured_pressure_kpa < 120.0) &&
        (jitter_us < MEDPULSE_DEADLINE_BUDGET_US);

    if (!hardware_clear) {
        sup->recovery_streak = 0;
        if (out_telemetry) {
            *out_telemetry = medpulse_step_cycle(sup, clean_sample);
        }
        return false;
    }

    sup->recovery_streak += 1;
    sup->state = SUPERVISOR_STATE_RECOVERY_VERIFY;

    if (sup->recovery_streak >= MEDPULSE_RECOVERY_MIN_CYCLES) {
        sup->motor_safe_latch = false;
        sup->latched_faults = FAULT_NONE;
        sup->state = SUPERVISOR_STATE_NOMINAL;
    }

    if (out_telemetry) {
        medpulse_cycle_output_t step_out = medpulse_step_cycle(sup, clean_sample);
        if (sup->motor_safe_latch) {
            step_out.state = SUPERVISOR_STATE_RECOVERY_VERIFY;
        }
        *out_telemetry = step_out;
    }

    return !sup->motor_safe_latch;
}

const char *medpulse_state_name(medpulse_supervisor_state_t state) {
    switch (state) {
        case SUPERVISOR_STATE_NOMINAL:         return "NOMINAL";
        case SUPERVISOR_STATE_DEGRADED_TMR:    return "DEGRADED_TMR";
        case SUPERVISOR_STATE_SAFE_LATCH:      return "MOTOR_SAFE_LATCH";
        case SUPERVISOR_STATE_RECOVERY_VERIFY: return "RECOVERY_VERIFY";
        default:                               return "UNKNOWN";
    }
}

const char *medpulse_tmr_status_name(medpulse_tmr_status_t status) {
    switch (status) {
        case TMR_STATUS_NOMINAL:          return "TMR_NOMINAL_3_OF_3";
        case TMR_STATUS_SINGLE_DRIFT:     return "TMR_DEGRADED_2_OF_3";
        case TMR_STATUS_MULTI_DIVERGENCE: return "TMR_FAULT_MULTI_DIVERGENCE";
        default:                          return "TMR_UNKNOWN";
    }
}

#ifdef __QNXNTO__
int medpulse_run_qnx_ipc_server(uint32_t max_messages) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = MEDPULSE_SCHED_PRIORITY;
    if (SchedSet(0, 0, SCHED_FIFO, &sp) == -1) {
        perror("SchedSet(SCHED_FIFO)");
        return -1;
    }

    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (chid == -1) {
        perror("ChannelCreate");
        return -1;
    }

    timer_t timer_id;
    struct sigevent ev;
    SIGEV_NONE_INIT(&ev);
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer_id) == -1) {
        perror("timer_create");
        ChannelDestroy(chid);
        return -1;
    }

    medpulse_supervisor_t sup;
    medpulse_init(&sup);

    uint32_t handled = 0;
    while (max_messages == 0 || handled < max_messages) {
        medpulse_ipc_request_t req;
        int rcvid = MsgReceive(chid, &req, sizeof(req), NULL);
        if (rcvid == -1) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (rcvid == 0) {
            /* Pulse received */
            continue;
        }

        medpulse_ipc_reply_t reply;
        memset(&reply, 0, sizeof(reply));
        if (req.msg_type == 1) {
            reply.status_code = 0;
            reply.telemetry = medpulse_step_cycle(&sup, &req.input);
        } else if (req.msg_type == 2) {
            bool ok = medpulse_attempt_recovery(&sup, req.recovery_key, &req.input, &reply.telemetry);
            reply.status_code = ok ? 0 : -1;
        } else {
            reply.status_code = -2;
        }

        MsgReply(rcvid, EOK, &reply, sizeof(reply));
        handled += 1;
    }

    timer_delete(timer_id);
    ChannelDestroy(chid);
    return 0;
}
#endif

static int report_test(const char *name, bool passed, const char *detail) {
    printf("[%s] %-44s | %s\n", passed ? "PASS" : "FAIL", name, detail);
    return passed ? 0 : 1;
}

int medpulse_run_self_tests(void) {
    int failures = 0;
    printf("=== MedPulse QNX 8.0 Safety Supervisor C11 Self-Test ===\n");
#ifdef __QNXNTO__
    printf("Target: QNX 8.0 Neutrino (__QNXNTO__) | SCHED_FIFO Prio %d | Budget < %.0f us\n",
           MEDPULSE_SCHED_PRIORITY, MEDPULSE_DEADLINE_BUDGET_US);
#else
    printf("Target: POSIX Host Verification Build | QNX SCHED_FIFO Prio %d Model | Budget < %.0f us\n",
           MEDPULSE_SCHED_PRIORITY, MEDPULSE_DEADLINE_BUDGET_US);
#endif
    printf("--------------------------------------------------------------------------\n");

    /* Test 1: TMR 3-of-3 agreement */
    {
        medpulse_tmr_sample_t s = { 6.00, 6.10, 5.95 };
        medpulse_tmr_vote_t v = medpulse_vote_tmr(s);
        bool ok = (v.status == TMR_STATUS_NOMINAL) &&
                  (v.isolated_channel == -1) &&
                  (fabs(v.voted_value - 6.016667) < 0.01);
        failures += report_test("TMR 3-of-3 Sensor Agreement", ok, medpulse_tmr_status_name(v.status));
    }

    /* Test 2: TMR 1-sensor drift isolation */
    {
        medpulse_tmr_sample_t s = { 6.20, 14.50, 6.15 };
        medpulse_tmr_vote_t v = medpulse_vote_tmr(s);
        bool ok = (v.status == TMR_STATUS_SINGLE_DRIFT) &&
                  (v.isolated_channel == 1) &&
                  (fabs(v.voted_value - 6.175) < 0.01);
        failures += report_test("TMR Single-Channel Drift Isolation", ok, "Isolated drifted transducer B (idx=1)");
    }

    /* Test 3: TMR 2-sensor divergence fault trip */
    {
        medpulse_tmr_sample_t s = { 2.00, 8.50, 15.20 };
        medpulse_tmr_vote_t v = medpulse_vote_tmr(s);
        bool ok = (v.status == TMR_STATUS_MULTI_DIVERGENCE);
        failures += report_test("TMR Multi-Channel Divergence Fault", ok, medpulse_tmr_status_name(v.status));
    }

    /* Test 4: Bounded PID actuation & slew rate limiting */
    {
        medpulse_supervisor_t sup;
        medpulse_init(&sup);
        medpulse_cycle_input_t in = { { 0.0, 0.0, 0.0 }, 25.0, 120.0, 40.0, 32.0 };
        medpulse_cycle_output_t out = medpulse_step_cycle(&sup, &in);
        bool ok = (!out.motor_safe_latch) &&
                  (out.commanded_torque_ncm > 0.0) &&
                  (out.commanded_torque_ncm <= MEDPULSE_MAX_TORQUE_SLEW_NCM + 1e-6) &&
                  (out.commanded_infusion_mlh <= MEDPULSE_MAX_INFUSION_SLEW_MLH + 1e-6);
        failures += report_test("PID Actuation Bounds & Slew Limiting", ok, "Torque & infusion clamped to slew step");
    }

    /* Test 5: Deadline jitter watchdog trip (>= 250 us) */
    {
        medpulse_supervisor_t sup;
        medpulse_init(&sup);
        medpulse_cycle_input_t in = { { 5.0, 5.05, 4.98 }, 5.0, 35.0, 42.0, 278.4 };
        medpulse_cycle_output_t out = medpulse_step_cycle(&sup, &in);
        bool ok = (!out.deadline_met) &&
                  out.motor_safe_latch &&
                  ((out.active_faults & FAULT_DEADLINE_JITTER) != 0U) &&
                  (out.commanded_torque_ncm == 0.0) &&
                  (out.commanded_infusion_mlh == 0.0);
        failures += report_test("Deadline Jitter Watchdog (<250us)", ok, "278.4us overrun latched MOTOR_SAFE_LATCH");
    }

    /* Test 6: Occlusion / over-torque interlock latch persistence */
    {
        medpulse_supervisor_t sup;
        medpulse_init(&sup);
        medpulse_cycle_input_t occ = { { 19.4, 19.6, 19.5 }, 6.0, 40.0, 134.0, 28.0 };
        medpulse_cycle_output_t out1 = medpulse_step_cycle(&sup, &occ);

        medpulse_cycle_input_t clean = { { 5.0, 5.0, 5.0 }, 5.0, 40.0, 45.0, 24.0 };
        medpulse_cycle_output_t out2 = medpulse_step_cycle(&sup, &clean);

        bool ok = out1.motor_safe_latch &&
                  out2.motor_safe_latch &&
                  (out2.state == SUPERVISOR_STATE_SAFE_LATCH) &&
                  (out2.commanded_torque_ncm == 0.0) &&
                  (out2.commanded_infusion_mlh == 0.0);
        failures += report_test("Occlusion Interlock Latch Persistence", ok, "Latch holds zero energy after fault clears");
    }

    /* Test 7: Explicit recovery verification (bad key rejected, 3 clean cycles pass) */
    {
        medpulse_supervisor_t sup;
        medpulse_init(&sup);
        medpulse_cycle_input_t occ = { { 20.0, 20.1, 19.9 }, 6.0, 40.0, 128.0, 20.0 };
        medpulse_step_cycle(&sup, &occ);

        medpulse_cycle_input_t clean = { { 5.0, 5.02, 4.99 }, 5.0, 35.0, 42.0, 22.0 };
        medpulse_cycle_output_t rec_out;
        bool bad_key_ok = !medpulse_attempt_recovery(&sup, 0xDEADBEEFu, &clean, &rec_out);
        bool step1 = !medpulse_attempt_recovery(&sup, MEDPULSE_RECOVERY_VERIFY_KEY, &clean, &rec_out);
        bool step2 = !medpulse_attempt_recovery(&sup, MEDPULSE_RECOVERY_VERIFY_KEY, &clean, &rec_out);
        bool step3 = medpulse_attempt_recovery(&sup, MEDPULSE_RECOVERY_VERIFY_KEY, &clean, &rec_out);

        bool ok = bad_key_ok && step1 && step2 && step3 &&
                  (!rec_out.motor_safe_latch) &&
                  (rec_out.state == SUPERVISOR_STATE_NOMINAL) &&
                  (rec_out.commanded_torque_ncm > 0.0);
        failures += report_test("Explicit Safe-State Recovery Verification", ok, "Bad key rejected; 3 clean cycles unlocked");
    }

    printf("--------------------------------------------------------------------------\n");
    printf("Summary: %d/7 C11 verification tests passed.\n", 7 - failures);
    return failures == 0 ? 0 : 1;
}

int medpulse_run_simulate_json(void) {
    medpulse_supervisor_t sup;
    medpulse_init(&sup);

    struct sim_phase {
        const char *phase;
        medpulse_cycle_input_t in;
        bool attempt_recovery;
    };

    const struct sim_phase phases[] = {
        { "nominal_1",   { { 5.00, 5.04, 4.97 }, 5.2, 42.0, 44.0, 28.5 }, false },
        { "nominal_2",   { { 5.18, 5.21, 5.15 }, 5.2, 42.0, 45.0, 31.2 }, false },
        { "drift_ch_b",  { { 5.22, 11.90, 5.19 }, 5.2, 42.0, 46.0, 41.0 }, false },
        { "bus_jitter",  { { 5.20, 5.23, 5.18 }, 5.2, 42.0, 46.5, 294.7 }, false },
        { "occlusion",   { { 19.1, 19.3, 19.0 }, 5.2, 42.0, 136.0, 38.0 }, false },
        { "recover_1",   { { 5.05, 5.07, 5.03 }, 5.2, 42.0, 44.0, 26.0 }, true },
        { "recover_2",   { { 5.10, 5.12, 5.08 }, 5.2, 42.0, 44.0, 25.4 }, true },
        { "recover_3",   { { 5.16, 5.18, 5.15 }, 5.2, 42.0, 44.0, 24.8 }, true }
    };

    size_t n = sizeof(phases) / sizeof(phases[0]);
    printf("{\n  \"supervisor\": \"MedPulse QNX 8.0\",\n  \"priority\": %d,\n  \"budgetUs\": %.1f,\n  \"frames\": [\n",
           MEDPULSE_SCHED_PRIORITY, MEDPULSE_DEADLINE_BUDGET_US);

    for (size_t i = 0; i < n; i++) {
        medpulse_cycle_output_t out;
        if (phases[i].attempt_recovery) {
            medpulse_attempt_recovery(&sup, MEDPULSE_RECOVERY_VERIFY_KEY, &phases[i].in, &out);
        } else {
            out = medpulse_step_cycle(&sup, &phases[i].in);
        }

        printf("    {\"tick\": %llu, \"phase\": \"%s\", \"state\": \"%s\", \"tmrStatus\": \"%s\", "
               "\"votedForceN\": %.3f, \"isolatedChannel\": %d, \"torqueNcm\": %.3f, "
               "\"infusionMlh\": %.3f, \"jitterUs\": %.2f, \"deadlineMet\": %s, \"motorSafeLatch\": %s}%s\n",
               (unsigned long long)out.tick,
               phases[i].phase,
               medpulse_state_name(out.state),
               medpulse_tmr_status_name(out.tmr.status),
               out.tmr.voted_value,
               out.tmr.isolated_channel,
               out.commanded_torque_ncm,
               out.commanded_infusion_mlh,
               out.measured_jitter_us,
               out.deadline_met ? "true" : "false",
               out.motor_safe_latch ? "true" : "false",
               (i + 1 < n) ? "," : "");
    }

    printf("  ]\n}\n");
    return 0;
}

int main(int argc, char **argv) {
    if (argc > 1) {
        if (strcmp(argv[1], "--self-test") == 0) {
            return medpulse_run_self_tests();
        }
        if (strcmp(argv[1], "--simulate-json") == 0) {
            return medpulse_run_simulate_json();
        }
#ifdef __QNXNTO__
        if (strcmp(argv[1], "--qnx-ipc-server") == 0) {
            return medpulse_run_qnx_ipc_server(0);
        }
#endif
        if (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0) {
            printf("Usage: %s [--self-test | --simulate-json]\n", argv[0]);
            return 0;
        }
        fprintf(stderr, "Unknown option: %s\nUsage: %s [--self-test | --simulate-json]\n", argv[1], argv[0]);
        return 2;
    }

    return medpulse_run_self_tests();
}
