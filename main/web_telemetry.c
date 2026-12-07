#include "web_telemetry.h"
#include "sdkconfig.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdatomic.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_server.h"

#ifdef CONFIG_IDF_TARGET_ESP32S3
#include "telemetry_esp.h"
#endif

static const char *TAG = "WEB_TELEM";

#define TELEM_PUSH_PERIOD_MS 100

// HTML file "web/index.html"
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

#ifndef CONFIG_IDF_TARGET_ESP32S3
// Demo backend for targets without the UART telemetry receiver.
#define NUM_STREAM_VARS 60
#define NUM_PARAMS      60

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

static float         s_var_values[NUM_STREAM_VARS];
static dummy_param_t s_params[NUM_PARAMS];
static uint32_t      s_sim_tick = 0;

static void backend_data_init(void) {
    for (int i = 0; i < NUM_PARAMS; i++) {
        snprintf(s_params[i].name, sizeof(s_params[i].name), "%s", k_param_specs[i].name);
        s_params[i].min   = k_param_specs[i].min;
        s_params[i].max   = k_param_specs[i].max;
        s_params[i].value = k_param_specs[i].def_val;
    }
}

static void backend_update_stream_vars(void) {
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
}

static uint8_t backend_set_param(uint8_t idx, float req_val, float *applied_val) {
    if (idx >= NUM_PARAMS || isnan(req_val) || isinf(req_val)) {
        return 2;
    }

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

    ESP_LOGI(TAG, "Param [%u] (%s) -> %.4f (status=%u)",
             idx, s_params[idx].name, val, status);
    return status;
}
#endif

#define MAX_WS_CLIENTS 4
#define WS_FRAME_SIZE 1600
#define WS_COMMAND_SIZE 2048

typedef struct {
    int fd;
    uint32_t *subscribed;
#ifdef CONFIG_IDF_TARGET_ESP32S3
    size_t schema_revision;
    size_t schema_next_id;
#endif
} ws_client_t;

/* Client state and message buffers are used only by the HTTP server task. */
static httpd_handle_t s_httpd;
static ws_client_t s_clients[MAX_WS_CLIENTS];
static char s_frame[WS_FRAME_SIZE];
static atomic_bool s_push_pending;

static size_t backend_variable_count(void) {
#ifdef CONFIG_IDF_TARGET_ESP32S3
    return telemetry_esp_metadata_state(NULL);
#else
    return NUM_STREAM_VARS;
#endif
}

static ws_client_t *ws_find_client(int fd) {
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        if (s_clients[i].fd == fd) {
            return &s_clients[i];
        }
    }
    return NULL;
}

static void ws_remove_client(ws_client_t *client) {
    free(client->subscribed);
    *client = (ws_client_t){.fd = -1};
}

static ws_client_t *ws_register_client(int fd) {
    ws_client_t *client = ws_find_client(-1);
    if (client == NULL) {
        httpd_sess_trigger_close(s_httpd, s_clients[0].fd);
        ws_remove_client(&s_clients[0]);
        memmove(s_clients, s_clients + 1, (MAX_WS_CLIENTS - 1) * sizeof(*s_clients));
        client = &s_clients[MAX_WS_CLIENTS - 1];
    }
    *client = (ws_client_t){.fd = fd};
    return client;
}

static esp_err_t ws_send_text(int fd, const char *text, size_t len) {
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = len,
    };
    return httpd_ws_send_frame_async(s_httpd, fd, &frame);
}

#ifdef CONFIG_IDF_TARGET_ESP32S3
/* The wire protocol uses ASCII names. Escape JSON delimiters and control bytes. */
static void ws_escape_name(const char *name, char *out) {
    for (; *name != '\0'; name++) {
        unsigned char ch = *name;
        if (ch < 32 || ch >= 127) {
            out += sprintf(out, "\\u%04x", (unsigned int)ch);
        } else {
            if (ch == '"' || ch == '\\') {
                *out++ = '\\';
            }
            *out++ = ch;
        }
    }
    *out = '\0';
}

static esp_err_t ws_send_schema(ws_client_t *client, size_t count, size_t announced) {
    if (announced == 0) {
        return ESP_OK;
    }
    if (client->schema_next_id == count) {
        if (client->schema_revision == announced) {
            return ESP_OK;
        }
        client->schema_next_id = 0;
    }
    if (client->schema_next_id == 0) {
        client->schema_revision = announced;
    }

    static char name[6 * TELEMETRY_VARIABLE_NAME_MAX_LENGTH + 1];
    static const char prefix[] = "{\"type\":\"metadata\",\"vars\":[";
    const size_t start = sizeof(prefix) - 1;
    size_t pos = start;
    memcpy(s_frame, prefix, start);

    size_t id;
    for (id = client->schema_next_id; id < count; id++) {
        telemetry_metadata_rx_t variable;
        if (!telemetry_esp_read_metadata(id, &variable)) {
            continue;
        }

        ws_escape_name(variable.name, name);
        size_t remaining = sizeof(s_frame) - pos - sizeof("]}");
        int written = snprintf(s_frame + pos, remaining,
                               "%s{\"idx\":%u,\"name\":\"%s\",\"type\":%u,\"writable\":%s}",
                               pos == start ? "" : ",", (unsigned int)id, name,
                               (unsigned int)variable.type, variable.writable ? "true" : "false");
        if (written < 0 || (size_t)written >= remaining) {
            break;
        }
        pos += written;
    }

    if (pos > start) {
        memcpy(s_frame + pos, "]}", 2);
        esp_err_t err = ws_send_text(client->fd, s_frame, pos + 2);
        if (err != ESP_OK) {
            return err;
        }
    }
    client->schema_next_id = id;
    return ESP_OK;
}
#else
static esp_err_t ws_send_demo_schema(int fd) {
    const size_t cap = 8192;
    char *buf = malloc(cap);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    size_t pos = snprintf(buf, cap, "{\"type\":\"schema\",\"vars\":[");
    for (int i = 0; i < NUM_STREAM_VARS && pos < cap - 128; i++) {
        pos += snprintf(buf + pos, cap - pos, "%s\"%s\"",
                        i == 0 ? "" : ",", k_var_names[i]);
    }

    pos += snprintf(buf + pos, cap - pos, "],\"params\":[");
    for (int i = 0; i < NUM_PARAMS && pos < cap - 160; i++) {
        pos += snprintf(buf + pos, cap - pos,
                        "%s{\"idx\":%d,\"name\":\"%s\",\"min\":%.6g,\"max\":%.6g,\"val\":%.6g}",
                        i == 0 ? "" : ",", i, s_params[i].name,
                        s_params[i].min, s_params[i].max, s_params[i].value);
    }

    pos += snprintf(buf + pos, cap - pos, "]}");
    esp_err_t err = ws_send_text(fd, buf, pos);
    free(buf);
    return err;
}
#endif

static esp_err_t ws_subscribe(ws_client_t *client, const char *json) {
    const char *list = strstr(json, "\"vars\"");
    if (list == NULL || (list = strchr(list, '[')) == NULL) {
        return ESP_OK;
    }

    size_t count = backend_variable_count();
    if (count == 0) {
        return ESP_OK;
    }

    size_t words = (count + 31) / 32;
    if (client->subscribed == NULL) {
        client->subscribed = calloc(words, sizeof(*client->subscribed));
        if (client->subscribed == NULL) {
            return ESP_ERR_NO_MEM;
        }
    } else if (strstr(json, "\"append\":true") == NULL) {
        memset(client->subscribed, 0, words * sizeof(*client->subscribed));
    }

    for (const char *p = list + 1; *p != '\0' && *p != ']'; p++) {
        if (isdigit((unsigned char)*p) || *p == '-') {
            char *end;
            long id = strtol(p, &end, 10);
            if (end != p) {
                if (id >= 0 && (size_t)id < count) {
                    client->subscribed[id / 32] |= UINT32_C(1) << (id % 32);
                }
                p = end - 1;
            }
        }
    }
    return ESP_OK;
}

#ifdef CONFIG_IDF_TARGET_ESP32S3
static const char *ws_numeric_field(const char *json, const char *key) {
    const char *field = strstr(json, key);
    if (field == NULL) {
        return NULL;
    }
    field += strlen(key);
    while (isspace((unsigned char)*field)) {
        field++;
    }
    return *field == ':' ? field + 1 : NULL;
}

static bool ws_number_ends_field(const char *start, const char *end) {
    if (start == end) {
        return false;
    }
    while (isspace((unsigned char)*end)) {
        end++;
    }
    return *end == ',' || *end == '}';
}

static esp_err_t ws_write_variable(ws_client_t *client, const char *json) {
    const char *id_field = ws_numeric_field(json, "\"idx\"");
    const char *value_field = ws_numeric_field(json, "\"val\"");
    if (id_field == NULL) {
        return ESP_OK;
    }

    char *end;
    errno = 0;
    long id = strtol(id_field, &end, 10);
    if (errno == ERANGE || id < 0 || id > UINT16_MAX ||
        !ws_number_ends_field(id_field, end)) {
        return ESP_OK;
    }

    const char *error = "Invalid value";
    float applied = 0.0f;
    if (value_field != NULL) {
        float value = strtof(value_field, &end);
        if (isfinite(value) && ws_number_ends_field(value_field, end)) {
            telemetry_write_status_t status;
            esp_err_t err = telemetry_esp_write_float((uint16_t)id, value, &status, &applied);
            if (err == ESP_OK) {
                switch (status) {
                case TELEMETRY_WRITE_OK: error = NULL; break;
                case TELEMETRY_WRITE_UNKNOWN_VARIABLE: error = "Unknown variable"; break;
                case TELEMETRY_WRITE_READ_ONLY: error = "Read-only variable"; break;
                case TELEMETRY_WRITE_UNSUPPORTED_TYPE: error = "Unsupported type"; break;
                case TELEMETRY_WRITE_INVALID_VALUE: break;
                }
            } else {
                error = err == ESP_ERR_TIMEOUT ? "No STM32 acknowledgment" : "Telemetry UART unavailable";
            }
        }
    }

    char ack[128];
    int len;
    if (error == NULL) {
        len = snprintf(ack, sizeof(ack), "{\"type\":\"ack\",\"idx\":%ld,\"val\":%.9g,\"status\":0}",
                       id, applied);
    } else {
        len = snprintf(ack, sizeof(ack), "{\"type\":\"ack\",\"idx\":%ld,\"error\":\"%s\",\"status\":2}",
                       id, error);
    }
    return ws_send_text(client->fd, ack, len);
}
#endif

static esp_err_t ws_handle_client_json(ws_client_t *client, const char *json) {
    if (strstr(json, "\"sub\"") != NULL) {
        return ws_subscribe(client, json);
    }

#ifdef CONFIG_IDF_TARGET_ESP32S3
    if (strstr(json, "\"set\"") != NULL) {
        return ws_write_variable(client, json);
    }
#else
    if (strstr(json, "\"set\"") != NULL) {
        const char *p_idx = strstr(json, "\"idx\"");
        const char *p_val = strstr(json, "\"val\"");
        if (p_idx && p_val) {
            p_idx = strchr(p_idx, ':');
            p_val = strchr(p_val, ':');
            if (p_idx && p_val) {
                char *end_idx;
                char *end_val;
                long idx = strtol(p_idx + 1, &end_idx, 10);
                float req_val = strtof(p_val + 1, &end_val);

                if (end_idx != p_idx + 1 && end_val != p_val + 1 && idx >= 0 && idx <= UINT8_MAX) {
                    float applied = 0.0f;
                    uint8_t status = backend_set_param((uint8_t)idx, req_val, &applied);
                    char ack[128];
                    int len = snprintf(ack, sizeof(ack),
                                       "{\"type\":\"ack\",\"idx\":%u,\"val\":%.6g,\"status\":%u}",
                                       (unsigned int)idx, applied, status);
                    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
                        if (s_clients[i].fd >= 0) {
                            ws_send_text(s_clients[i].fd, ack, len);
                        }
                    }
                }
            }
        }
    }
#endif
    return ESP_OK;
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
#ifdef CONFIG_IDF_TARGET_ESP32S3
    if (httpd_ws_get_fd_info(s_httpd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "WebSocket upgrade required");
    }
#endif
    ws_client_t *client = ws_find_client(fd);
    if (client == NULL) {
        client = ws_register_client(fd);
        ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", fd);
#ifndef CONFIG_IDF_TARGET_ESP32S3
        esp_err_t err = ws_send_demo_schema(fd);
        if (err != ESP_OK) {
            return err;
        }
#endif
    }
    if (req->method == HTTP_GET) {
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK || frame.len == 0) {
        return err;
    }
    if (frame.len >= WS_COMMAND_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    char *buf = malloc(frame.len + 1);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }

    frame.payload = (uint8_t *)buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err == ESP_OK && frame.type == HTTPD_WS_TYPE_TEXT) {
        buf[frame.len] = '\0';
        err = ws_handle_client_json(client, buf);
    }
    free(buf);
    return err;
}

static void on_ws_client_close(httpd_handle_t hd, int fd) {
    ws_client_t *client = ws_find_client(fd);
    if (client != NULL) {
        ESP_LOGI(TAG, "WebSocket client disconnected (fd=%d)", fd);
        ws_remove_client(client);
    }
    close(fd);
}

static esp_err_t ws_send_samples(const ws_client_t *client, size_t count, uint32_t ts_ms) {
    const size_t start = snprintf(s_frame, sizeof(s_frame), "{\"type\":\"data\",\"t\":%lu,\"v\":[",
                                  (unsigned long)ts_ms);
    size_t pos = start;
    for (size_t id = 0; id < count; id++) {
        bool subscribed = client->subscribed != NULL
            ? (client->subscribed[id / 32] & (UINT32_C(1) << (id % 32))) != 0
            : id < 8;
        if (!subscribed) {
            continue;
        }
#ifdef CONFIG_IDF_TARGET_ESP32S3
        telemetry_metadata_rx_t variable;
        if (!telemetry_esp_read_metadata(id, &variable) || !variable.has_value ||
            !isfinite(variable.value)) {
            continue;
        }
        float value = variable.value;
#else
        float value = s_var_values[id];
#endif
        char sample[40];
        size_t len = snprintf(sample, sizeof(sample), "[%u,%.9g]", (unsigned int)id, value);
        if (pos + len + sizeof(",]}") > sizeof(s_frame)) {
            memcpy(s_frame + pos, "]}", 2);
            esp_err_t err = ws_send_text(client->fd, s_frame, pos + 2);
            if (err != ESP_OK) {
                return err;
            }
            pos = start;
        }
        if (pos != start) {
            s_frame[pos++] = ',';
        }
        memcpy(s_frame + pos, sample, len);
        pos += len;
    }

    if (pos > start) {
        memcpy(s_frame + pos, "]}", 2);
        return ws_send_text(client->fd, s_frame, pos + 2);
    }
    return ESP_OK;
}

static void ws_push_telemetry(void *arg) {
#ifdef CONFIG_IDF_TARGET_ESP32S3
    size_t announced;
    size_t count = telemetry_esp_metadata_state(&announced);
#else
    size_t count = backend_variable_count();
    bool connected = false;
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        connected |= s_clients[i].fd >= 0;
    }
    if (connected) {
        backend_update_stream_vars();
    }
#endif
    uint32_t ts_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        ws_client_t *client = &s_clients[i];
        if (client->fd < 0) {
            continue;
        }

        esp_err_t err = ESP_OK;
#ifdef CONFIG_IDF_TARGET_ESP32S3
        err = ws_send_schema(client, count, announced);
        if (err == ESP_OK && client->schema_next_id < count) {
            continue;
        }
#endif
        if (err == ESP_OK) {
            err = ws_send_samples(client, count, ts_ms);
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "WS send error (fd=%d): %s", client->fd, esp_err_to_name(err));
            httpd_sess_trigger_close(s_httpd, client->fd);
            ws_remove_client(client);
        }
    }
    atomic_store(&s_push_pending, false);
}

static void web_telemetry_tx_task(void *arg) {
    TickType_t last_wake_time = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(TELEM_PUSH_PERIOD_MS));
        if (!atomic_exchange(&s_push_pending, true) &&
            httpd_queue_work(s_httpd, ws_push_telemetry, NULL) != ESP_OK) {
            atomic_store(&s_push_pending, false);
        }
    }
}

esp_err_t web_telemetry_start(void) {
#ifndef CONFIG_IDF_TARGET_ESP32S3
    backend_data_init();
#endif
    for (size_t i = 0; i < MAX_WS_CLIENTS; i++) {
        s_clients[i].fd = -1;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32769;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.close_fn = on_ws_client_close;
    config.task_priority = 1;
    config.core_id = 0;

    esp_err_t err = httpd_start(&s_httpd, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t index = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = http_index_handler,
    };
    const httpd_uri_t websocket = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_endpoint_handler,
        .is_websocket = true,
    };
    err = httpd_register_uri_handler(s_httpd, &index);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(s_httpd, &websocket);
    }
    if (err == ESP_OK &&
        xTaskCreatePinnedToCore(web_telemetry_tx_task, "web_telem_tx", 4096,
                                NULL, 1, NULL, 0) != pdPASS) {
        err = ESP_ERR_NO_MEM;
    }
    if (err != ESP_OK) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Web Telemetry started on http://<dap.local>/ (10 Hz multi-client)");
    return ESP_OK;
}
