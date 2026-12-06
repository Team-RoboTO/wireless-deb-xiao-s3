#include "web_telemetry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_server.h"

static const char *TAG = "WEB_TELEM";

#define NUM_STREAM_VARS      60
#define NUM_PARAMS           60
#define TELEM_PUSH_PERIOD_MS 100  // 10 volte al secondo (10 Hz)

// HTML file "web/index.html"
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

// ============================================================================
// BACKEND DUMMY DATA GEN, to rewrite after complete integration the telemetry
// ============================================================================

typedef struct {
    char  name[24];
    float min;
    float max;
    float value;
} dummy_param_t;

typedef struct {
    const char *name;
    float min;
    float max;
    float def_val;
} dummy_param_spec_t;

static const char *const k_var_names[NUM_STREAM_VARS] = {
    /* 00..07 */
    "V_bus_V",        "I_phaseA_A",     "I_phaseB_A",     "Speed_rpm",
    "Temp_MOS_C",     "Duty_Cycle",     "I_d_A",          "I_q_A",
    /* 08..15 */
    "I_phaseC_A",     "I_bus_A",        "V_d_V",          "V_q_V",
    "V_alpha_V",      "V_beta_V",       "P_elec_W",       "Elec_Angle_deg",
    /* 16..23 */
    "Mech_Angle_deg", "Torque_Nm",      "Accel_rpms",     "Enc_Pos_cnt",
    "Enc_Vel_rpm",    "Hall_State",     "Obs_Speed_rpm",  "Obs_Flux_mWb",
    /* 24..31 */
    "PID_Spd_Err",    "PID_Spd_Int",    "PID_Spd_Out",    "PID_Id_Out_V",
    "PID_Id_Int_V",   "PID_Iq_Out_V",   "PID_Iq_Int_V",   "Mod_Index",
    /* 32..39 */
    "PWM_Duty_A",     "PWM_Duty_B",     "PWM_Duty_C",     "V_gate_V",
    "V_3v3_V",        "V_5v0_V",        "V_ref_int_V",    "ADC_Vbus_raw",
    /* 40..47 */
    "Temp_Motor_C",   "Temp_MCU_C",     "Temp_Amb_C",     "Fan_Duty_pct",
    "Heatsink_dT_C",  "I_rms_A",        "I_peak_A",       "Energy_Wh",
    /* 48..55 */
    "FOC_State",      "Fault_Flags",    "Warn_Flags",     "Loop_Time_us",
    "CPU_Load_pct",   "CAN_Rx_Hz",      "CAN_Tx_Hz",      "UART_Drop_cnt",
    /* 56..59*/
    "Aux_ADC0_V",     "Aux_ADC1_V",     "Debug_Ramp",     "Debug_Noise"
};

static const dummy_param_spec_t k_param_specs[NUM_PARAMS] = {
    /* 00..07 */
    { "V_bus_nom_V",      0.0f,    60.0f,   24.0f  },
    { "I_amp_A",          0.0f,    30.0f,    2.5f  },
    { "I_phaseB_gain",    0.0f,     5.0f,    1.0f  },
    { "Target_rpm",       0.0f,  6000.0f, 1500.0f  },
    { "Temp_MOS_base_C", 15.0f,   110.0f,   38.0f  },
    { "Duty_base",        0.0f,     1.0f,    0.45f },
    { "I_d_ref_A",      -20.0f,    20.0f,    0.0f  },
    { "I_q_ref_A",      -30.0f,    30.0f,    4.2f  },
    /* 08..15 */
    { "I_phaseC_ofs_A", -10.0f,    10.0f,    0.0f  },
    { "I_bus_scale",      0.0f,     5.0f,    1.0f  },
    { "V_d_ff_V",       -24.0f,    24.0f,    1.5f  },
    { "V_q_ff_V",       -24.0f,    24.0f,   12.0f  },
    { "V_alpha_gain",     0.0f,     3.0f,    1.0f  },
    { "V_beta_gain",      0.0f,     3.0f,    1.0f  },
    { "P_load_W",         0.0f,  1000.0f,   45.0f  },
    { "Angle_ofs_deg", -180.0f,   180.0f,    0.0f  },
    /* 16..23 */
    { "Mech_ofs_deg",  -180.0f,   180.0f,   15.0f  },
    { "Torque_ref_Nm",  -15.0f,    15.0f,    0.85f },
    { "Accel_lim_rpms",   0.0f,  5000.0f,  250.0f  },
    { "Enc_PPR",        100.0f, 16384.0f, 4096.0f  },
    { "Enc_filt_alpha",   0.01f,    1.0f,    0.25f },
    { "Hall_sector_ofs",  0.0f,     5.0f,    0.0f  },
    { "Obs_gain",         0.0f,    10.0f,    1.0f  },
    { "Flux_nom_mWb",     1.0f,   200.0f,   14.5f  },
    /* 24..31 */
    { "Kp_speed",         0.0f,    50.0f,    1.25f },
    { "Ki_speed",         0.0f,    20.0f,    0.15f },
    { "Kd_speed",         0.0f,    10.0f,    0.05f },
    { "Kp_Id",            0.0f,    50.0f,    2.40f },
    { "Ki_Id",            0.0f,   500.0f,   45.0f  },
    { "Kp_Iq",            0.0f,    50.0f,    2.40f },
    { "Ki_Iq",            0.0f,   500.0f,   45.0f  },
    { "Mod_max",          0.1f,     1.15f,   0.95f },
    /* 32..39 */
    { "PWM_deadtime_ns",  0.0f,  2000.0f,  350.0f  },
    { "PWM_freq_kHz",     5.0f,   100.0f,   20.0f  },
    { "PWM_min_duty",     0.0f,     0.2f,    0.02f },
    { "V_gate_ref_V",     8.0f,    18.0f,   12.0f  },
    { "V_3v3_cal",        0.9f,     1.1f,    1.0f  },
    { "V_5v0_cal",        0.9f,     1.1f,    1.0f  },
    { "V_ref_trim_mV",  -50.0f,    50.0f,    0.0f  },
    { "ADC_vbus_gain",    0.5f,     1.5f,    1.0f  },
    /* 40..47 */
    { "Temp_Mot_ofs_C", -20.0f,    50.0f,    0.0f  },
    { "Temp_MCU_ofs_C", -20.0f,    30.0f,    0.0f  },
    { "Temp_Amb_set_C",   0.0f,    60.0f,   24.0f  },
    { "Fan_min_pct",      0.0f,   100.0f,   20.0f  },
    { "Thermal_R_CW",     0.1f,    10.0f,    1.2f  },
    { "I_lim_A",          1.0f,    50.0f,   15.0f  },
    { "I_ocp_A",          5.0f,    80.0f,   25.0f  },
    { "Energy_scale",     0.0f,    10.0f,    1.0f  },
    /* 48..55 */
    { "Force_State",      0.0f,     7.0f,    4.0f  },
    { "Fault_Mask",       0.0f,   255.0f,    0.0f  },
    { "Warn_Mask",        0.0f,   255.0f,    1.0f  },
    { "Loop_Load_us",     0.0f,   200.0f,   28.0f  },
    { "CPU_Base_pct",     5.0f,    95.0f,   32.0f  },
    { "CAN_Target_Hz",    0.0f,  1000.0f,  100.0f  },
    { "CAN_Div",          1.0f,    10.0f,    2.0f  },
    { "UART_Err_inj",     0.0f,   100.0f,    0.0f  },
    /* 56..59 */
    { "Aux0_gain",        0.0f,    10.0f,    1.0f  },
    { "Aux1_ofs_V",      -5.0f,     5.0f,    0.5f  },
    { "Ramp_step",        0.1f,    50.0f,    1.0f  },
    { "Noise_amp",        0.0f,   100.0f,   25.0f  }
};

static SemaphoreHandle_t s_data_mutex = NULL;
static char          s_var_names[NUM_STREAM_VARS][24];
static float         s_var_values[NUM_STREAM_VARS];
static dummy_param_t s_params[NUM_PARAMS];
static uint32_t      s_sim_tick = 0;

static void backend_data_init(void) {
    s_data_mutex = xSemaphoreCreateMutex();

    for (int i = 0; i < NUM_STREAM_VARS; i++) {
        snprintf(s_var_names[i], sizeof(s_var_names[i]), "%s", k_var_names[i]);
        s_var_values[i] = 0.0f;
    }

    for (int i = 0; i < NUM_PARAMS; i++) {
        snprintf(s_params[i].name, sizeof(s_params[i].name), "%s", k_param_specs[i].name);
        s_params[i].min   = k_param_specs[i].min;
        s_params[i].max   = k_param_specs[i].max;
        s_params[i].value = k_param_specs[i].def_val;
    }
}

static void backend_read_stream_vars(float *out_vars) {
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);

    s_sim_tick++;
    float t = (float)s_sim_tick * 0.1f; // step 0.1 s (10 Hz)

    // 00..07: Main values
    s_var_values[0] = s_params[0].value + 0.4f * sinf(t * 0.7f);
    s_var_values[1] = s_params[1].value * sinf(t * 1.5f);
    s_var_values[2] = s_params[1].value * s_params[2].value * cosf(t * 1.5f);
    s_var_values[3] = s_params[3].value * (0.98f + 0.02f * sinf(t * 0.5f));
    s_var_values[4] = s_params[4].value + fmodf(t * 0.2f, 12.0f);
    s_var_values[5] = s_params[5].value + 0.1f * sinf(t);
    s_var_values[6] = s_params[6].value + 0.15f * sinf(t * 2.1f);
    s_var_values[7] = s_params[7].value + 0.25f * cosf(t * 1.3f);

    // 08..15: Currents, Voltages DQ/Alfa-Beta, pwoer, electric angle
    s_var_values[8]  = -(s_var_values[1] + s_var_values[2]) + s_params[8].value;
    s_var_values[9]  = s_params[9].value * (1.8f + 0.3f * sinf(t * 0.9f));
    s_var_values[10] = s_params[10].value + 0.2f * sinf(t * 1.8f);
    s_var_values[11] = s_params[11].value + 0.5f * cosf(t * 1.1f);
    s_var_values[12] = s_params[12].value * 11.5f * sinf(t * 1.5f);
    s_var_values[13] = s_params[13].value * 11.5f * cosf(t * 1.5f);
    s_var_values[14] = s_params[14].value + 4.0f * sinf(t * 0.6f);
    s_var_values[15] = fmodf(fmodf(t * 36.0f + s_params[15].value, 360.0f) + 360.0f, 360.0f);

    // 16..23: Mechanics, encoder, Hall, osservatore
    float ppr = (s_params[19].value > 1.0f) ? s_params[19].value : 1.0f;
    s_var_values[16] = fmodf(fmodf(t * 9.0f + s_params[16].value, 360.0f) + 360.0f, 360.0f);
    s_var_values[17] = s_params[17].value * (0.96f + 0.04f * sinf(t * 1.2f));
    s_var_values[18] = s_params[18].value * cosf(t * 0.5f);
    s_var_values[19] = fmodf((float)s_sim_tick * 17.0f, ppr);
    s_var_values[20] = s_params[3].value * (1.0f - 0.03f * s_params[20].value * sinf(t));
    s_var_values[21] = (float)(((int)(s_sim_tick / 3) + (int)s_params[21].value) % 6 + 1);
    s_var_values[22] = s_params[22].value * s_var_values[3];
    s_var_values[23] = s_params[23].value + 0.3f * sinf(t * 0.4f);

    // 24..31: PID and modulation
    float kp_spd = (s_params[24].value > 0.01f) ? s_params[24].value : 0.01f;
    s_var_values[24] = (s_params[3].value - s_var_values[3]) / kp_spd;
    s_var_values[25] = s_params[25].value * (12.0f + 2.0f * sinf(t * 0.3f));
    s_var_values[26] = s_var_values[25] + s_params[26].value * cosf(t * 0.8f);
    s_var_values[27] = s_params[27].value * 0.4f * sinf(t * 2.0f);
    s_var_values[28] = s_params[28].value * 0.02f * cosf(t * 0.5f);
    s_var_values[29] = s_params[29].value * 1.1f + 0.3f * sinf(t * 1.4f);
    s_var_values[30] = s_params[30].value * 0.15f + 0.2f * cosf(t * 0.6f);
    s_var_values[31] = s_params[31].value * (0.65f + 0.15f * sinf(t * 0.7f));

    // 32..39: PWM, gate driver, board voltages , ADC
    s_var_values[32] = 0.5f + 0.35f * sinf(t * 1.5f) - (s_params[32].value * 1e-5f);
    s_var_values[33] = 0.5f + 0.35f * cosf(t * 1.5f) + (s_params[33].value * 1e-4f);
    s_var_values[34] = fmaxf(s_params[34].value, 0.5f - 0.35f * sinf(t * 1.5f));
    s_var_values[35] = s_params[35].value + 0.08f * sinf(t * 0.9f);
    s_var_values[36] = 3.30f * s_params[36].value + 0.01f * sinf(t * 1.1f);
    s_var_values[37] = 5.02f * s_params[37].value + 0.02f * cosf(t * 0.8f);
    s_var_values[38] = 1.210f + (s_params[38].value * 0.001f);
    s_var_values[39] = s_var_values[0] * 85.0f * s_params[39].value;

    // 40..47: Temps, fan, energy
    s_var_values[40] = 42.0f + s_params[40].value + 2.5f * sinf(t * 0.15f);
    s_var_values[41] = 35.5f + s_params[41].value + 0.8f * cosf(t * 0.25f);
    s_var_values[42] = s_params[42].value + 0.3f * sinf(t * 0.1f);
    s_var_values[43] = fmaxf(s_params[43].value, 35.0f + 15.0f * sinf(t * 0.3f));
    s_var_values[44] = s_params[44].value * (s_var_values[14] * 0.15f);
    s_var_values[45] = fminf(s_params[45].value, fabsf(s_var_values[1]) * 0.707f + 0.8f);
    s_var_values[46] = fminf(s_params[46].value, s_params[1].value * 1.05f);
    s_var_values[47] = (float)s_sim_tick * 0.002f * s_params[47].value;

    // 48..55: states, fault, CPU, CAN, UART
    float can_div = (s_params[54].value >= 1.0f) ? s_params[54].value : 1.0f;
    s_var_values[48] = s_params[48].value;
    s_var_values[49] = s_params[49].value;
    s_var_values[50] = s_params[50].value;
    s_var_values[51] = s_params[51].value + (float)(rand() % 5);
    s_var_values[52] = s_params[52].value + 3.0f * sinf(t * 0.9f);
    s_var_values[53] = s_params[53].value + ((float)(rand() % 3) - 1.0f);
    s_var_values[54] = s_params[53].value / can_div;
    s_var_values[55] = s_params[55].value;

    // 56..59: auxiliary and debug
    float rand_norm = ((float)(rand() % 2001) / 1000.0f) - 1.0f; // -1.0 .. +1.0
    s_var_values[56] = s_params[56].value * (1.65f + 0.5f * sinf(t));
    s_var_values[57] = s_params[57].value + 0.4f * cosf(t * 1.7f);
    s_var_values[58] = fmodf((float)s_sim_tick * s_params[58].value, 1000.0f);
    s_var_values[59] = s_params[59].value * rand_norm;

    memcpy(out_vars, s_var_values, sizeof(float) * NUM_STREAM_VARS);
    xSemaphoreGive(s_data_mutex);
}

static uint8_t backend_set_param(uint8_t idx, float req_val, float *applied_val) {
    if (idx >= NUM_PARAMS || isnan(req_val) || isinf(req_val)) {
        return 2;
    }

    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    uint8_t status = 0;
    float val = req_val;

    //Clamping --> set to max or min if out of boundaries 
    if (val < s_params[idx].min) {
        val = s_params[idx].min;
        status = 1;
    } else if (val > s_params[idx].max) {
        val = s_params[idx].max;
        status = 1;
    }

    s_params[idx].value = val;
    *applied_val = val;
    xSemaphoreGive(s_data_mutex);

    ESP_LOGI(TAG, "Param [%u] (%s) -> %.4f (status=%u)",
             idx, s_params[idx].name, val, status);
    return status;
}

// ============================================================================
// SECTION 2: HTTP SERVER + WEBSOCKET MULTI-CLIENT + FREERTOS TASK 10 HZ
// ============================================================================

#define MAX_WS_CLIENTS 4

typedef struct {
    int      fd;
    uint64_t mask;
} ws_client_t;

static httpd_handle_t s_httpd = NULL;
static ws_client_t    s_clients[MAX_WS_CLIENTS];
static portMUX_TYPE   s_ws_mux = portMUX_INITIALIZER_UNLOCKED;

typedef struct {
    int    fd;
    size_t len;
    char   payload[];
} ws_async_job_t;

static bool ws_register_client(int fd) {
    if (fd < 0) return false;
    bool is_new = false;
    int free_slot = -1;

    portENTER_CRITICAL(&s_ws_mux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            portEXIT_CRITICAL(&s_ws_mux);
            return false;
        }
        if (s_clients[i].fd < 0 && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot < 0) {
        for (int i = 0; i < MAX_WS_CLIENTS - 1; i++) {
            s_clients[i] = s_clients[i + 1];
        }
        free_slot = MAX_WS_CLIENTS - 1;
    }
    s_clients[free_slot].fd   = fd;
    s_clients[free_slot].mask = 0x00000000000000FFULL;
    is_new = true;
    portEXIT_CRITICAL(&s_ws_mux);

    return is_new;
}

static void ws_remove_client(int fd) {
    if (fd < 0) return;
    portENTER_CRITICAL(&s_ws_mux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            s_clients[i].fd   = -1;
            s_clients[i].mask = 0;
        }
    }
    portEXIT_CRITICAL(&s_ws_mux);
}

static bool ws_is_client_active(int fd) {
    if (fd < 0) return false;
    bool active = false;
    portENTER_CRITICAL(&s_ws_mux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            active = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_ws_mux);
    return active;
}

static void ws_set_client_mask(int fd, uint64_t mask) {
    portENTER_CRITICAL(&s_ws_mux);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            s_clients[i].mask = mask;
            break;
        }
    }
    portEXIT_CRITICAL(&s_ws_mux);
}

static void ws_async_send_worker(void *arg) {
    ws_async_job_t *job = (ws_async_job_t *)arg;
    if (s_httpd != NULL && ws_is_client_active(job->fd)) {
        httpd_ws_frame_t pkt = {
            .final      = true,
            .fragmented = false,
            .type       = HTTPD_WS_TYPE_TEXT,
            .payload    = (uint8_t *)job->payload,
            .len        = job->len
        };
        esp_err_t err = httpd_ws_send_frame_async(s_httpd, job->fd, &pkt);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "WS send error (fd=%d): %s", job->fd, esp_err_to_name(err));
            ws_remove_client(job->fd);
        }
    }
    free(job);
}

static void ws_queue_text(int fd, const char *text, size_t len) {
    if (s_httpd == NULL || fd < 0 || text == NULL) return;

    ws_async_job_t *job = (ws_async_job_t *)malloc(sizeof(ws_async_job_t) + len + 1);
    if (!job) {
        ESP_LOGE(TAG, "Out of memory for WS packet");
        return;
    }
    job->fd  = fd;
    job->len = len;
    memcpy(job->payload, text, len + 1);

    if (httpd_queue_work(s_httpd, ws_async_send_worker, job) != ESP_OK) {
        free(job);
    }
}

static void ws_send_schema(int fd) {
    const size_t cap = 8192;
    char *buf = (char *)malloc(cap);
    if (!buf) {
        ESP_LOGE(TAG, "Out of memory for WS schema");
        return;
    }

    int pos = snprintf(buf, cap, "{\"type\":\"schema\",\"vars\":[");

    xSemaphoreTake(s_data_mutex, portMAX_DELAY);

    for (int i = 0; i < NUM_STREAM_VARS && pos < (int)cap - 128; i++) {
        pos += snprintf(buf + pos, cap - (size_t)pos, "%s\"%s\"",
                        (i == 0) ? "" : ",", s_var_names[i]);
    }

    pos += snprintf(buf + pos, cap - (size_t)pos, "],\"params\":[");

    for (int i = 0; i < NUM_PARAMS && pos < (int)cap - 160; i++) {
        pos += snprintf(buf + pos, cap - (size_t)pos,
                        "%s{\"idx\":%d,\"name\":\"%s\",\"min\":%.6g,\"max\":%.6g,\"val\":%.6g}",
                        (i == 0) ? "" : ",",
                        i, s_params[i].name, s_params[i].min, s_params[i].max, s_params[i].value);
    }

    xSemaphoreGive(s_data_mutex);

    pos += snprintf(buf + pos, cap - (size_t)pos, "]}");
    if (pos > 0 && pos < (int)cap) {
        ws_queue_text(fd, buf, (size_t)pos);
    }
    free(buf);
}

static void ws_handle_client_json(int fd, const char *json_text) {
    if (!json_text) return;

    // 1. command "sub": {"type":"sub","vars":[0,1,2,...]}
    if (strstr(json_text, "\"sub\"") != NULL) {
        const char *p = strstr(json_text, "\"vars\"");
        if (p) {
            p = strchr(p, '[');
            if (p) {
                p++;
                uint64_t new_mask = 0;
                while (*p && *p != ']') {
                    if (isdigit((unsigned char)*p) || *p == '-') {
                        char *endp = NULL;
                        long idx = strtol(p, &endp, 10);
                        if (endp == p) break;
                        if (idx >= 0 && idx < NUM_STREAM_VARS) {
                            new_mask |= (1ULL << idx);
                        }
                        p = endp;
                    } else {
                        p++;
                    }
                }
                ws_set_client_mask(fd, new_mask);
            }
        }
        return;
    }

    // 2. command "set": {"type":"set","idx":0,"val":2.5}
    if (strstr(json_text, "\"set\"") != NULL) {
        const char *p_idx = strstr(json_text, "\"idx\"");
        const char *p_val = strstr(json_text, "\"val\"");
        if (p_idx && p_val) {
            p_idx = strchr(p_idx, ':');
            p_val = strchr(p_val, ':');
            if (p_idx && p_val) {
                char *end_idx = NULL;
                char *end_val = NULL;
                long idx = strtol(p_idx + 1, &end_idx, 10);
                float req_val = strtof(p_val + 1, &end_val);

                if (end_idx != (p_idx + 1) && end_val != (p_val + 1) &&
                    idx >= 0 && idx <= 255) {
                    float applied_val = 0.0f;
                    uint8_t status = backend_set_param((uint8_t)idx, req_val, &applied_val);

                    char ack_buf[128];
                    int n = snprintf(ack_buf, sizeof(ack_buf),
                                     "{\"type\":\"ack\",\"idx\":%u,\"val\":%.6g,\"status\":%u}",
                                     (unsigned int)idx, applied_val, status);
                    if (n > 0) {
                        ws_client_t snapshot[MAX_WS_CLIENTS];
                        portENTER_CRITICAL(&s_ws_mux);
                        memcpy(snapshot, s_clients, sizeof(snapshot));
                        portEXIT_CRITICAL(&s_ws_mux);

                        for (int i = 0; i < MAX_WS_CLIENTS; i++) {
                            if (snapshot[i].fd >= 0) {
                                ws_queue_text(snapshot[i].fd, ack_buf, (size_t)n);
                            }
                        }
                    }
                }
            }
        }
    }
}

static esp_err_t http_index_handler(httpd_req_t *req) {
    size_t html_len = (size_t)(index_html_end - index_html_start);
    if (html_len > 0 && index_html_start[html_len - 1] == '\0') {
        html_len--;
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)index_html_start, html_len);
}

static esp_err_t ws_endpoint_handler(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);

    if (req->method == HTTP_GET) {
        if (ws_register_client(fd)) {
            ESP_LOGI(TAG, "WebSocket handshake (fd=%d)", fd);
            ws_send_schema(fd);
        }
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;

    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        return ret;
    }

    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        ws_remove_client(fd);
        return ESP_OK;
    }

    if (ws_register_client(fd)) {
        ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);
        ws_send_schema(fd);
    }

    if (ws_pkt.len > 0 && ws_pkt.len < 2048) {
        char *buf = (char *)malloc(ws_pkt.len + 1);
        if (!buf) return ESP_ERR_NO_MEM;

        ws_pkt.payload = (uint8_t *)buf;
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret == ESP_OK && ws_pkt.type == HTTPD_WS_TYPE_TEXT) {
            buf[ws_pkt.len] = '\0';
            ws_handle_client_json(fd, buf);
        }
        free(buf);
    }

    return ret;
}

static void on_ws_client_close(httpd_handle_t hd, int sockfd) {
    if (ws_is_client_active(sockfd)) {
        ESP_LOGI(TAG, "WebSocket client disconnected (fd=%d)", sockfd);
        ws_remove_client(sockfd);
    }
    close(sockfd);
}

static void web_telemetry_tx_task(void *pvParameters) {
    TickType_t last_wake_time = xTaskGetTickCount();
    float vars[NUM_STREAM_VARS];
    char json_buf[1600];
    ws_client_t snapshot[MAX_WS_CLIENTS];

    while (1) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(TELEM_PUSH_PERIOD_MS));

        portENTER_CRITICAL(&s_ws_mux);
        memcpy(snapshot, s_clients, sizeof(snapshot));
        portEXIT_CRITICAL(&s_ws_mux);

        bool any_active = false;
        for (int c = 0; c < MAX_WS_CLIENTS; c++) {
            if (snapshot[c].fd >= 0 && snapshot[c].mask != 0) {
                any_active = true;
                break;
            }
        }
        if (!any_active) continue;

        backend_read_stream_vars(vars);
        uint32_t ts_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

        for (int c = 0; c < MAX_WS_CLIENTS; c++) {
            int fd = snapshot[c].fd;
            uint64_t mask = snapshot[c].mask;
            if (fd < 0 || mask == 0) continue;

            int pos = snprintf(json_buf, sizeof(json_buf), "{\"type\":\"data\",\"t\":%lu,\"v\":[",
                               (unsigned long)ts_ms);

            bool first = true;
            for (int i = 0; i < NUM_STREAM_VARS; i++) {
                if (mask & (1ULL << i)) {
                    int written = snprintf(json_buf + pos, sizeof(json_buf) - (size_t)pos,
                                           "%s[%d,%.4f]", first ? "" : ",", i, vars[i]);
                    if (written < 0 || pos + written >= (int)sizeof(json_buf) - 8) {
                        break;
                    }
                    pos += written;
                    first = false;
                }
            }

            pos += snprintf(json_buf + pos, sizeof(json_buf) - (size_t)pos, "]}");
            ws_queue_text(fd, json_buf, (size_t)pos);
        }
    }
}

esp_err_t web_telemetry_start(void) {
    backend_data_init();

    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        s_clients[i].fd   = -1;
        s_clients[i].mask = 0x00000000000000FFULL;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port      = 80;
    config.ctrl_port        = 32769;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.close_fn         = on_ws_client_close;
    config.task_priority    = 1;
    config.core_id          = 0;

    esp_err_t err = httpd_start(&s_httpd, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start httpd: %s", esp_err_to_name(err));
        return err;
    }

    httpd_uri_t uri_index = {
        .uri      = "/",
        .method   = HTTP_GET,
        .handler  = http_index_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(s_httpd, &uri_index);

    httpd_uri_t uri_ws = {
        .uri          = "/ws",
        .method       = HTTP_GET,
        .handler      = ws_endpoint_handler,
        .user_ctx     = NULL,
        .is_websocket = true
    };
    httpd_register_uri_handler(s_httpd, &uri_ws);

    xTaskCreatePinnedToCore(
        web_telemetry_tx_task,
        "web_telem_tx",
        4096,
        NULL,
        1,
        NULL,
        0
    );

    ESP_LOGI(TAG, "Web Telemetry started on http://<dap.local>/ (10 Hz multi-client)");
    return ESP_OK;
}