#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the Tello text-SDK UDP server (control 8889, state 8890).
 * Safe to call before Wi-Fi is up. */
void tello_api_start(void);

#ifdef __cplusplus
}
#endif
