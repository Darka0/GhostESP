// cmd_nrf24.c
// NRF24 analyzer command.

#include "core/commands.h"
#include "core/esp_comm_manager.h"
#include "core/glog.h"
#include "managers/nrf24_remote_manager.h"
#include "sdkconfig.h"
#if defined(CONFIG_WITH_SCREEN) && (defined(CONFIG_HAS_NRF24) || defined(CONFIG_HAS_NRF24_REMOTE))
#include "managers/views/nrf24_analyzer_view.h"
#endif
#include <string.h>
#include <stdlib.h>

void handle_nrf24_cmd(int argc, char **argv) {
    if (argc < 2) {
        glog("Usage: nrf24 <start|stop|pause|resume|status|state|jam|jamstop|mjscan|mjlist|mjstop>\n");
        glog("  jam <wifi|ble|bt|zigbee|usb|rc|video|full> [fhss]  (TX! jams 2.4GHz)\n");
        glog("  mjscan [sec]  = MouseJack scanner (detect vulnerable HID dongles; no inject)\n");
        return;
    }

    const char *sub = argv[1];
    (void)sub;
    bool remote_request = esp_comm_manager_is_remote_command();

#if defined(CONFIG_WITH_SCREEN) && (defined(CONFIG_HAS_NRF24) || defined(CONFIG_HAS_NRF24_REMOTE))
    if (strcmp(sub, "state") == 0) {
        if (argc >= 3) {
            nrf24_analyzer_view_update_remote_state(argv[2]);
        }
        return;
    }
#endif

#ifdef CONFIG_HAS_NRF24
    bool stream_to_peer = remote_request && esp_comm_manager_is_connected();

    if (strcmp(sub, "start") == 0) {
        bool ok = nrf24_remote_manager_start(stream_to_peer);
        if (ok) {
            glog("NRF24 analyzer started\n");
            glog("NRF24 cfg: SPI%d MOSI=%d MISO=%d SCK=%d CSN=%d CE=%d\n",
                 CONFIG_NRF24_SPI_HOST,
                 CONFIG_NRF24_SPI_MOSI_PIN,
                 CONFIG_NRF24_SPI_MISO_PIN,
                 CONFIG_NRF24_SPI_SCK_PIN,
                 CONFIG_NRF24_CSN_PIN,
                 CONFIG_NRF24_CE_PIN);
            if (stream_to_peer) {
                esp_comm_manager_send_command("nrf24", "state started");
            }
        } else {
            glog("NRF24 analyzer failed to start: %s\n", nrf24_remote_manager_get_last_error());
            glog("NRF24 cfg: SPI%d MOSI=%d MISO=%d SCK=%d CSN=%d CE=%d\n",
                 CONFIG_NRF24_SPI_HOST,
                 CONFIG_NRF24_SPI_MOSI_PIN,
                 CONFIG_NRF24_SPI_MISO_PIN,
                 CONFIG_NRF24_SPI_SCK_PIN,
                 CONFIG_NRF24_CSN_PIN,
                 CONFIG_NRF24_CE_PIN);
            if (stream_to_peer) {
                esp_comm_manager_send_command("nrf24", "state error");
            }
        }
        return;
    }

    if (strcmp(sub, "jam") == 0) {
        int mode = (argc >= 3) ? nrf24_remote_manager_jam_mode_from_name(argv[2]) : 0;
        if (mode < 0) {
            glog("Unknown jam mode: %s\n", argv[2]);
            glog("Modes: wifi ble bt zigbee usb rc video full\n");
            return;
        }
        bool fhss = (argc >= 4 && strcmp(argv[3], "fhss") == 0);
        if (nrf24_remote_manager_jam_start(mode, fhss)) {
            glog("NRF24 JAMMER started: mode=%s hop=%s\n",
                 nrf24_remote_manager_jam_mode_name(mode), fhss ? "fhss" : "seq");
            glog("WARNING: TX active, jamming 2.4GHz. Auto-stops after safety timeout. 'nrf24 jamstop' to stop.\n");
        } else {
            glog("NRF24 jam failed: %s\n", nrf24_remote_manager_get_last_error());
        }
        return;
    }

    if (strcmp(sub, "jamstop") == 0) {
        nrf24_remote_manager_jam_stop();
        glog("NRF24 jammer stopping\n");
        return;
    }

    if (strcmp(sub, "mjscan") == 0) {
        int sec = (argc >= 3) ? atoi(argv[2]) : 0;
        if (nrf24_remote_manager_mj_start(sec)) {
            glog("MouseJack scan started (detection only). Emits MJ_DEV lines.\n");
        } else {
            glog("MouseJack scan failed: %s\n", nrf24_remote_manager_get_last_error());
        }
        return;
    }

    if (strcmp(sub, "mjlist") == 0) {
        nrf24_remote_manager_mj_list();
        return;
    }

    if (strcmp(sub, "mjstop") == 0) {
        nrf24_remote_manager_mj_stop();
        glog("MouseJack scan stopping\n");
        return;
    }

    if (strcmp(sub, "stop") == 0) {
        if (nrf24_remote_manager_mj_is_running()) {
            nrf24_remote_manager_mj_stop();
            glog("MouseJack scan stopping\n");
            return;
        }
        if (nrf24_remote_manager_jam_is_running()) {
            nrf24_remote_manager_jam_stop();
            glog("NRF24 jammer stopping\n");
            return;
        }
        if (!nrf24_remote_manager_is_running()) {
            glog("NRF24 analyzer already stopped\n");
            if (stream_to_peer) {
                esp_comm_manager_send_command("nrf24", "state stopped");
            }
            return;
        }
        nrf24_remote_manager_stop();
        glog("NRF24 analyzer stopping\n");
        if (stream_to_peer) {
            esp_comm_manager_send_command("nrf24", "state stopped");
        }
        return;
    }

    if (strcmp(sub, "pause") == 0) {
        if (!nrf24_remote_manager_is_running()) {
            glog("NRF24 analyzer is not running\n");
            if (stream_to_peer) {
                esp_comm_manager_send_command("nrf24", "state error");
            }
            return;
        }
        nrf24_remote_manager_set_paused(true);
        glog("NRF24 analyzer paused\n");
        if (stream_to_peer) {
            esp_comm_manager_send_command("nrf24", "state paused");
        }
        return;
    }

    if (strcmp(sub, "resume") == 0) {
        if (!nrf24_remote_manager_is_running()) {
            glog("NRF24 analyzer is not running\n");
            if (stream_to_peer) {
                esp_comm_manager_send_command("nrf24", "state error");
            }
            return;
        }
        nrf24_remote_manager_set_paused(false);
        glog("NRF24 analyzer resumed\n");
        if (stream_to_peer) {
            esp_comm_manager_send_command("nrf24", "state resumed");
        }
        return;
    }

    if (strcmp(sub, "status") == 0) {
        glog("NRF24 running: %s\n", nrf24_remote_manager_is_running() ? "yes" : "no");
        glog("NRF24 jammer: %s\n", nrf24_remote_manager_jam_is_running() ? "yes" : "no");
        glog("NRF24 mousejack scan: %s\n", nrf24_remote_manager_mj_is_running() ? "yes" : "no");
        glog("NRF24 paused: %s\n", nrf24_remote_manager_is_paused() ? "yes" : "no");
        glog("NRF24 last error: %s\n", nrf24_remote_manager_get_last_error());
        glog("NRF24 cfg: SPI%d MOSI=%d MISO=%d SCK=%d CSN=%d CE=%d\n",
             CONFIG_NRF24_SPI_HOST,
             CONFIG_NRF24_SPI_MOSI_PIN,
             CONFIG_NRF24_SPI_MISO_PIN,
             CONFIG_NRF24_SPI_SCK_PIN,
             CONFIG_NRF24_CSN_PIN,
             CONFIG_NRF24_CE_PIN);
        return;
    }

    glog("Unknown nrf24 subcommand: %s\n", sub);
#else
#ifdef CONFIG_HAS_NRF24_REMOTE
    glog("NRF24 local scanner not enabled on this build (remote/display role only)\n");
#else
    glog("NRF24 not enabled on this build\n");
#endif
    if (remote_request && esp_comm_manager_is_connected()) {
        esp_comm_manager_send_command("nrf24", "state error");
    }
#endif
}
