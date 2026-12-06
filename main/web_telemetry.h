#ifndef WEB_TELEMETRY_H
#define WEB_TELEMETRY_H

#include "esp_err.h"

/**
 * @brief Avvia il server HTTP/WebSocket sulla porta 80 e il task FreeRTOS
 *        che invia la telemetria al browser 2 volte al secondo (2 Hz).
 */
esp_err_t web_telemetry_start(void);

#endif // WEB_TELEMETRY_H