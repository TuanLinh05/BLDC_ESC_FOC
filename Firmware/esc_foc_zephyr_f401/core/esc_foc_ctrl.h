#ifndef ESC_FOC_CTRL_H
#define ESC_FOC_CTRL_H

#include "esc_foc_observer.h"
#include "esc_foc_smo.h"
#include "esc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ESC_FOC_COG_BINS 256u /* 256-bin circular Anti-Cogging LUT (1.406 deg/bin, 512 B SRAM) */

/* Tunable FOC motor, current-loop, observer, and outer speed-loop parameters
 * (defaults grounded in 2026-12-07 real bench data for A2212 1000KV on ESC_BTL_01122026) */
typedef struct {
    uint8_t  pole_pairs;          /* 7 for A2212 1000KV (12N14P) */
    float    rs_ohm;              /* 0.105 Ohm post-mod warm nominal (cold IDENT 92.7 mOhm) */
    float    ls_h;                /* 25e-6 H typical A2212 phase inductance */
    float    flux_wb;             /* 0.000895 Wb linear BEMF fit 2000-8500 RPM (895.1 uWb) */
    float    curr_bw_hz;          /* 250 Hz inner d-q current loop bandwidth */
    float    obs_bw_rads;         /* 2000 rad/s Ortega flux observer convergence rate */
    float    pll_bw_rads;         /* 600 rad/s angle-tracking PLL bandwidth */

    float    iq_max_a;            /* Max stator current limit (default 6.0 A for 12V adapter) */
    float    align_curr_a;        /* Alignment d-axis current (default 1.5 A) */
    uint16_t align_ms;            /* Alignment hold time (250 ms) */
    float    if_ramp_iq_a;        /* Sensorless I-f ramp q-axis current (1.8 A) */
    float    handover_erpm;       /* Sensorless I-f -> Observer handover speed (6000 eRPM ~ 857 RPM) */
    float    if_accel_erpm_s;     /* Sensorless I-f ramp acceleration (8000 eRPM/s -> ~0.75 s) */

    float    deadtime_frac;       /* PWM feedforward dead-time comp (0.012f = 12 pm default, 0..40 pm) */
    float    obs_dt_frac;         /* Observer-side inverter dead-time drop fraction (~1.2us/62.5us = 0.0215f) */
    float    h6_kr_ohm;           /* 6th-harmonic synchronous PR gain in d-q (Ohm; 0 disables; default 0.70) */
    float    duty_min;            /* 0.05f (5% min SVPWM duty: 3.125 us > 1.2 us dead-time) */
    float    duty_max;            /* 0.95f (95% max SVPWM duty) */
    float    mod_max;             /* 0.90f (90% linear hexagon radius margin) */

    /* Outer cascaded Speed PI (outputs target Iq in Amps) */
    float    spd_kp_a_per_rpm;    /* 0.0020 A/RPM */
    float    spd_ki_a_per_rpms;   /* 0.0120 A/(RPM*s) */

    /* Huong 2 / Stage 1 advanced sensorless controls (v3.3 -> v3.4) */
    float    rpm_slew_rate;       /* Speed reference ramp limit (RPM/s; 0 disables; default 6000) */
    float    fw_max_id_a;         /* Max negative Field-Weakening d-axis current (A; 0 disables) */
    float    vbus_regen_start_v;  /* Start tapering regenerative braking Iq above this Vbus (12.8 V) */
    float    vbus_regen_max_v;    /* Clamp regenerative braking Iq to 0 above this Vbus (13.6 V) */
    bool     flying_start_en;     /* Passive 35 ms BEMF catch before ALIGN when starting sensorless */
    bool     delay_comp_en;       /* 1.0 * omega_e * Ts digital-delay InvPark lead (TIM1 RCR=0) */
    float    dob_bw_hz;           /* Load-torque DOB Q-filter bandwidth (Hz; 0 disables; default 15) */
    float    rotor_j_kgm2;        /* Rotor+load inertia J for DOB (kg*m^2; default 4.5e-6) */

    /* MT6701 magnetic encoder calibration & v3.6/v3.9 cascaded Position Control + Persistent Home */
    float    enc_zero_rad;        /* Mechanical angle (rad) where electrical d-axis == 0 */
    int8_t   enc_dir;             /* +1 or -1 */
    bool     enc_calibrated;
    float    home_zero_rad;       /* v3.9 Persistent dial 0-deg Home offset relative to enc_zero (rad) */
    bool     home_calibrated;     /* v3.9 True once FOC_HOME_SET saved -> survives power cycle! */
    float    pos_kp_rpm_deg;      /* Position P gain (RPM/deg; default 2.5 -> 15 rad/s outer BW) */
    float    pos_ki_rpm_degs;     /* Position I gain (RPM/(deg*s); default 0.40 for 0 static droop) */
    float    pos_kd_ratio;        /* Velocity damping ratio (0..1; default 0.05) */
    float    pos_max_rpm;         /* Max slew speed in position mode (RPM; default 1500) */
} esc_foc_params_t;

typedef struct {
    esc_foc_state_t  state;
    esc_foc_sensor_t sensor_mode;
    esc_foc_params_t par;

    /* Derived inner d-q PI gains & hot ISR reciprocals (auto-recomputed from Rs, Ls, curr_bw_hz, PP) */
    float kp_dq;
    float ki_dq;
    float rads_to_rpm;
    float ls_over_rs;

    /* Targets & mode setpoints */
    esc_foc_state_t  post_ramp_state; /* CLOSED_IQ or CLOSED_RPM after IF_RAMP */
    int8_t           dir_sign;        /* +1 (CW) or -1 (CCW) */
    float            open_vq_v;       /* Open-loop Vq voltage target (V) */
    float            open_erpm;       /* Open-loop electrical RPM */
    float            target_iq_a;     /* Target q-axis current (A) */
    float            target_rpm;      /* Target mechanical RPM (signed) */

    /* Active electrical angle & speed (from active angle source) */
    float            theta_e_rad;
    float            omega_e_rads;
    float            rpm_est;

    /* Measured & applied FOC vectors */
    float            i_alpha;
    float            i_beta;
    float            i_d;
    float            i_q;
    float            i_d_ref;
    float            i_q_ref;
    float            v_d;
    float            v_q;
    float            v_alpha_applied; /* Applied on previous tick (fed into observer) */
    float            v_beta_applied;
    float            duty_u;
    float            duty_v;
    float            duty_w;

    /* Controllers & Observers */
    float            id_integrator;
    float            iq_integrator;
    float            h6_d1;           /* 6th-harmonic d-axis resonant oscillator state 1 (V) */
    float            h6_d2;           /* 6th-harmonic d-axis resonant oscillator state 2 (V) */
    float            h6_q1;           /* 6th-harmonic q-axis resonant oscillator state 1 (V) */
    float            h6_q2;           /* 6th-harmonic q-axis resonant oscillator state 2 (V) */
    float            h6_cache_wr;     /* Cached 6*we for H6-PR sin/cos/phi_lead (<0 = dirty) */
    float            h6_sr;
    float            h6_cr;
    float            h6_sphi;
    float            h6_cphi;
    float            spd_integrator;
    float            rpm_cmd_ramped;  /* Slew-rate limited speed reference (RPM) */
    float            id_fw_a;         /* Active Field-Weakening d-axis current (<= 0 A) */
    float            last_vbus_v;     /* Filtered DC bus voltage for regen OVP limiter */
    float            dob_state_a;     /* Luenberger/Ohnishi DOB Q-filter internal state (A) */
    float            dob_iq_est_a;    /* Estimated equivalent load-torque current T_L / Kt (A) */
    bool             dob_init;
    float            hybrid_alpha;    /* Slew-rate-limited Hybrid blend weight [0=SMO .. 1=Ortega] */
    esc_foc_obs_t    obs;
    esc_foc_smo_t    smo;
    esc_foc_pll_t    enc_pll;
    esc_foc_pll_t    enc_mech_pll;    /* Mechanical-domain PLL (immune to 7-PP 1 kHz aliasing) */
    esc_foc_pll_t    fly_pll;

    /* v3.6.1 MT6701 2 kHz->16 kHz extrapolator & fast anti-cogging multi-turn position state */
    bool             enc_track_init;
    float            enc_prev_mech_rad;
    float            enc_mech_pred_rad;
    float            enc_time_since_sample_s;
    float            enc_omega_m_fast;    /* Ultra-low-lag 0.25 ms LPF mech velocity (rad/s) */
    float            pos_mech_rad;        /* Unwrapped multi-turn mechanical position (rad) */
    float            pos_target_rad;      /* Target multi-turn mechanical position (rad) */
    float            pos_integrator_rpm;  /* Anti-windup static holding current (A) */
    float            pos_stall_time_s;    /* Stationary/stalled dwell timer for zero-gap hold (s) */

    /* v3.7.0 Benchmark modes: Id square wave, Trajectory + FF (0..100%), Sensored 6-Step */
    float            id_sq_amp_a;         /* Square-wave d-axis step amplitude (0..+amp A) */
    float            id_sq_freq_hz;       /* Square-wave frequency (10..500 Hz) */
    float            id_sq_theta_e;       /* Locked d-axis electrical angle during FOC_ID_SQ */
    bool             id_sq_prev_hi;       /* Rising-edge detector for scope trigger sync */
    uint8_t          traj_type;           /* 0=Step, 1=Trapezoid 0->A->0, 2=Sin 0.5A(1-cos) */
    float            traj_start_rad;      /* Base angle when trajectory started (rad) */
    float            traj_amp_rad;        /* Trajectory stroke amplitude (rad) */
    float            traj_param;          /* Trap: cruise RPM; Sine: frequency (Hz) */
    float            traj_ff_gain;        /* Velocity feedforward gain [0.0 .. 1.0] */
    float            traj_t_s;            /* Elapsed trajectory clock (s) */
    float            traj_vel_ref_rpm;    /* Analytic reference velocity d(theta_ref)/dt (RPM) */
    float            traj_acc_ref_rpms;   /* v3.8 Analytic reference acceleration d2(theta_ref)/dt2 (RPM/s) */
    uint8_t          step6_elec_sec;      /* Rotor electrical sector 1..6 (42 transitions/rev @ 7PP) */
    uint8_t          step6_hi_ph;         /* Active PWM high-side phase (0=U, 1=V, 2=W) */
    uint8_t          step6_lo_ph;         /* Active sink low-side phase (0=U, 1=V, 2=W) */
    int8_t           step6_tq_sign;       /* Current 6-step torque polarity (+1 or -1) */
    float            step6_duty;          /* Active 6-step PWM duty [0.0 .. 0.85] */
    float            step6_i_int;         /* 6-step line-current PI integrator (V) */

    /* v3.8.0 Self-Learning Anti-Cogging LUT status (table stored once in esc_foc_ctrl.c -> 0 snap bloat) */
    bool             cog_cal_valid;       /* True once 2-pass CW+CCW cogging calibration completes */
    bool             cog_comp_en;         /* Runtime enable for 16 kHz Anti-Cogging feedforward */
    uint8_t          cog_cal_phase;       /* 0=CW lead, 1=CW sample, 2=CCW lead, 3=CCW sample */
    uint8_t          cog_cal_pct;         /* Progress [0..100%] */
    uint16_t         cog_peak_ma;         /* Peak learned cogging amplitude (mA) */
    uint16_t         cog_rms_ma;          /* RMS learned cogging amplitude (mA) */
    float            cog_cal_start_rad;   /* Starting mechanical angle for 2-pass sweep (rad) */

    /* State-machine timers & identification accumulators */
    float            state_time_s;
    float            if_erpm;
    float            ident_v1_sum;
    float            ident_i1_sum;
    uint32_t         ident_cnt1;
    float            ident_v_sum;
    float            ident_i_sum;
    uint32_t         ident_cnt;
    /* Phase 3 Ls 2 kHz single-bin DFT & Dynamic Flux ID accumulators */
    float            ident_ls_v_dc;
    float            ident_ls_vre;
    float            ident_ls_vim;
    float            ident_ls_ire;
    float            ident_ls_iim;
    uint32_t         ident_ls_ticks;
    float            ident_ed_sum;
    float            ident_eq_sum;
    uint32_t         ident_flux_cnt;
    /* Flying start passive BEMF accumulators */
    bool             fly_angle_init;
    float            fly_bemf_mag;
    float            fly_bemf_prev_rad;
    float            fly_omega_lpf;
    uint16_t         fly_valid_ticks;
    bool             flying_caught;

    float            align_mech_0_rad;
    uint16_t         obs_unlock_ms;
    bool             stall_fault;
    bool             ident_done;
    bool             ident_ls_done;
    bool             ident_flux_done;
    bool             align_done;
} esc_foc_t;

void esc_foc_params_default_a2212(esc_foc_params_t *p);
int  esc_foc_params_validate(const esc_foc_params_t *p);
void esc_foc_apply_params(esc_foc_t *foc, const esc_foc_params_t *p);

void esc_foc_init(esc_foc_t *foc);
void esc_foc_stop(esc_foc_t *foc);

/* Command entry points (0 on success, <0 on invalid bounds / unsafe direction reversal). */
int  esc_foc_start_open_vq(esc_foc_t *foc, float vq_v, float erpm, uint8_t dir);
int  esc_foc_start_iq(esc_foc_t *foc, float iq_a, esc_foc_sensor_t sensor);
int  esc_foc_start_rpm(esc_foc_t *foc, float target_rpm, uint8_t dir, esc_foc_sensor_t sensor);
int  esc_foc_start_pos(esc_foc_t *foc, float target_rad);
int  esc_foc_start_id_square(esc_foc_t *foc, float amp_a, float freq_hz);
int     esc_foc_start_traj(esc_foc_t *foc, uint8_t type, float amp_rad, float param,
                           float ff_gain, bool use_step6);
int     esc_foc_start_cal_cogging(esc_foc_t *foc);
int     esc_foc_set_cog_comp(esc_foc_t *foc, bool enable);
int16_t esc_foc_get_cog_bin_ma(uint16_t bin);
int     esc_foc_zero_pos(esc_foc_t *foc);
int     esc_foc_set_home(esc_foc_t *foc);
int     esc_foc_start_chime(esc_foc_t *foc, uint8_t song_id);
bool    esc_foc_chime_active(const esc_foc_t *foc);
void esc_foc_sync_encoder_idle(esc_foc_t *foc, float enc_mech_rad, bool enc_valid);
int  esc_foc_start_ident_rs(esc_foc_t *foc);
int  esc_foc_start_ident_flux(esc_foc_t *foc);
int  esc_foc_start_align_enc(esc_foc_t *foc);

/* 16 kHz fast FOC ISR step with explicit MT6701 fresh-sample flag & I2C transport-lag age. */
bool esc_foc_fast_step_enc(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                           float vu, float vv, float vw,
                           float enc_mech_rad, bool enc_valid,
                           bool enc_fresh, float enc_age_s, float dt_s,
                           float *out_du, float *out_dv, float *out_dw);

/* 16 kHz fast FOC ISR step with phase terminal voltages (vu, vv, vw) for passive Flying Start. */
bool esc_foc_fast_step_vph(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                           float vu, float vv, float vw,
                           float enc_mech_rad, bool enc_valid, float dt_s,
                           float *out_du, float *out_dv, float *out_dw);

/* Legacy 16 kHz fast FOC ISR step (delegates to esc_foc_fast_step_vph with vu=vv=vw=0). */
bool esc_foc_fast_step(esc_foc_t *foc, float ia, float ib, float ic, float v_bus,
                       float enc_mech_rad, bool enc_valid, float dt_s,
                       float *out_du, float *out_dv, float *out_dw);

/* 200 Hz (5 ms) slow control tick: outer Speed PI + observer-loss stall watchdog. */
void esc_foc_slow_tick(esc_foc_t *foc, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* ESC_FOC_CTRL_H */
