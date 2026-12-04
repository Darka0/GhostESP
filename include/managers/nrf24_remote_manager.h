#ifndef NRF24_REMOTE_MANAGER_H
#define NRF24_REMOTE_MANAGER_H

#include <stdbool.h>

bool nrf24_remote_manager_start(bool stream_to_peer);
void nrf24_remote_manager_stop(void);
void nrf24_remote_manager_set_paused(bool paused);
bool nrf24_remote_manager_is_running(void);
bool nrf24_remote_manager_is_paused(void);
const char *nrf24_remote_manager_get_last_error(void);

/* nRF24 jammer (const-carrier + channel hop). mode = index into the target table;
 * resolve a name ("wifi","ble","bt","zigbee","usb","rc","video","full") with
 * nrf24_remote_manager_jam_mode_from_name(). A hardware safety timeout auto-stops it. */
bool nrf24_remote_manager_jam_start(int mode, bool fhss);
void nrf24_remote_manager_jam_stop(void);
bool nrf24_remote_manager_jam_is_running(void);
int nrf24_remote_manager_jam_mode_count(void);
const char *nrf24_remote_manager_jam_mode_name(int i);
int nrf24_remote_manager_jam_mode_from_name(const char *name);

/* MouseJack SCANNER (detection only — no injection). Sweeps for vulnerable
 * Logitech/Microsoft wireless HID dongles; emits "MJ_DEV:<mac>,<type>,<ch>". */
bool nrf24_remote_manager_mj_start(int duration_sec);
void nrf24_remote_manager_mj_stop(void);
bool nrf24_remote_manager_mj_is_running(void);
void nrf24_remote_manager_mj_list(void);

#endif
