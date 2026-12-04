#ifndef MEDPULSE_QNX_H
#define MEDPULSE_QNX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* QNX 8.0 Neutrino RTOS Deterministic Scheduling & Safety Constants */
#define MEDPULSE_SCHED_PRIORITY        60
#define MEDPULSE_DEADLINE_BUDGET_US    250.0
#define MEDPULSE_TICK_PERIOD_US        1000.0

/* Triple Modular Redundancy (TMR) Transducer Bounds */
#define MEDPULSE_TMR_TOLERANCE_N       0.85
#define MEDPULSE_SENSOR_MIN_N          0.0
#define MEDPULSE_SENSOR_MAX_N          30.0
#define MEDPULSE_OCCLUSION_FORCE_N     18.0
#define MEDPULSE_OVER_TORQUE_NCM       42.0

/* Bounded PID & Slew-Rate Actuation Limits */
#define MEDPULSE_MAX_TORQUE_NCM        45.0
#define MEDPULSE_MAX_TORQUE_SLEW_NCM   6.5
#define MEDPULSE_MAX_INFUSION_MLH      120.0
#define MEDPULSE_MAX_INFUSION_SLEW_MLH 18.0

/* Explicit Hardware Recovery Key & Verification Cycles */
#define MEDPULSE_RECOVERY_VERIFY_KEY   0x4D505158u /* "MPQX" */
#define MEDPULSE_RECOVERY_MIN_CYCLES   3

typedef enum {
    TMR_STATUS_NOMINAL = 0,
    TMR_STATUS_SINGLE_DRIFT = 1,
    TMR_STATUS_MULTI_DIVERGENCE = 2
} medpulse_tmr_status_t;

typedef enum {
    SUPERVISOR_STATE_NOMINAL = 0,
    SUPERVISOR_STATE_DEGRADED_TMR = 1,
    SUPERVISOR_STATE_SAFE_LATCH = 2,
    SUPERVISOR_STATE_RECOVERY_VERIFY = 3
} medpulse_supervisor_state_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_TMR_SINGLE_DRIFT = 1 << 0,
    FAULT_TMR_MULTI_DIVERGENCE = 1 << 1,
    FAULT_OCCLUSION_OVERTORQUE = 1 << 2,
    FAULT_DEADLINE_JITTER = 1 << 3
} medpulse_fault_flags_t;

typedef struct {
    double ch_a;
    double ch_b;
    double ch_c;
} medpulse_tmr_sample_t;

typedef struct {
    medpulse_tmr_status_t status;
    double voted_value;
    int isolated_channel; /* -1 if none, else 0=A, 1=B, 2=C */
    double max_spread;
} medpulse_tmr_vote_t;

typedef struct {
    double kp;
    double ki;
    double kd;
    double integral;
    double prev_error;
    double last_torque_ncm;
    double last_infusion_mlh;
} medpulse_pid_state_t;

typedef struct {
    medpulse_tmr_sample_t force_sensors_n;
    double target_force_n;
    double target_infusion_mlh;
    double measured_pressure_kpa;
    double simulated_jitter_us; /* >= 0 injects deterministic latency test; < 0 measures host clock */
} medpulse_cycle_input_t;

typedef struct {
    uint64_t tick;
    medpulse_supervisor_state_t state;
    medpulse_tmr_vote_t tmr;
    uint32_t active_faults;
    bool motor_safe_latch;
    double commanded_torque_ncm;
    double commanded_infusion_mlh;
    double measured_jitter_us;
    bool deadline_met;
    uint32_t recovery_streak;
} medpulse_cycle_output_t;

typedef struct {
    medpulse_supervisor_state_t state;
    medpulse_pid_state_t pid;
    bool motor_safe_latch;
    uint32_t latched_faults;
    uint32_t recovery_streak;
    uint64_t tick_count;
    uint64_t deadline_violations;
    double peak_jitter_us;
    int qnx_priority;
} medpulse_supervisor_t;

/* QNX 8.0 IPC Message Envelope for Neutrino ChannelCreate / MsgReceive / MsgReply */
typedef struct {
    uint16_t msg_type;
    uint16_t flags;
    uint32_t recovery_key;
    medpulse_cycle_input_t input;
} medpulse_ipc_request_t;

typedef struct {
    int32_t status_code;
    medpulse_cycle_output_t telemetry;
} medpulse_ipc_reply_t;

void medpulse_init(medpulse_supervisor_t *sup);

medpulse_tmr_vote_t medpulse_vote_tmr(medpulse_tmr_sample_t sample);

medpulse_cycle_output_t medpulse_step_cycle(
    medpulse_supervisor_t *sup,
    const medpulse_cycle_input_t *input
);

bool medpulse_attempt_recovery(
    medpulse_supervisor_t *sup,
    uint32_t verification_key,
    const medpulse_cycle_input_t *clean_sample,
    medpulse_cycle_output_t *out_telemetry
);

const char *medpulse_state_name(medpulse_supervisor_state_t state);
const char *medpulse_tmr_status_name(medpulse_tmr_status_t status);

int medpulse_run_self_tests(void);
int medpulse_run_simulate_json(void);

#ifdef __QNXNTO__
int medpulse_run_qnx_ipc_server(uint32_t max_messages);
#endif

#ifdef __cplusplus
}
#endif

#endif /* MEDPULSE_QNX_H */
