#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the HTTP + WebSocket server task. Safe to call before Wi-Fi is up. */
void web_ui_start(void);

#ifdef __cplusplus
}
#endif
