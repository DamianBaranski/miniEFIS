#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Updating the RSU's firmware over the CAN bus, from the web
 * page (web_server.h), through the unit's own bootloader - what
 * tools/can_flash.py does from a PC (../miniEFIS_rsu,
 * docs/BOOTLOADER.md there).
 *
 * The image is the unit's signed application, rsu_app_signed.bin.
 * It is checked here first - header, device type, size and CRC - and
 * then written by a task of its own while the instruments keep running;
 * the page follows it with rsu_update_get_status(). Airspeed, and
 * the GPS if the RSU has one, are gone for the few seconds it takes.
 *
 * The unit only restarts into its bootloader below about 30 kt; above
 * that it refuses and nothing is touched. A unit whose application does
 * not answer is caught by switching it off and on while the update waits
 * for it (up to WAIT_FOR_BOOTLOADER_S): its bootloader listens for 150 ms
 * after every power-up. An update cut short leaves the unit in its
 * bootloader, from where it can simply be updated again.
 */

typedef enum {
    RSU_UPDATE_IDLE = 0,       /* none since the EFIS started */
    RSU_UPDATE_WAITING,        /* for the unit's bootloader */
    RSU_UPDATE_ERASING,
    RSU_UPDATE_WRITING,
    RSU_UPDATE_VERIFYING,
    RSU_UPDATE_STARTING,       /* the new application */
    RSU_UPDATE_DONE,
    RSU_UPDATE_FAILED,
} rsu_update_phase_t;

typedef struct {
    rsu_update_phase_t phase;
    uint8_t percent;                /* through the image, while writing */
    uint32_t image_bytes;
    char image_version[32];         /* "1.2.0 (build)" of the image sent */
    char message[128];              /* what is happening, or what failed */
} rsu_update_status_t;

/* Largest image there can be room for: an STM32F103CB, 128 KB, less the
 * 8 KB bootloader. The unit's bootloader says how much it really has. */
#define RSU_UPDATE_MAX_BYTES   (120 * 1024)

/*
 * Whether `image` is a signed application for the RSU: NULL
 * if so, else why not. `version`, if given, gets its version and build.
 */
const char *rsu_update_check(const uint8_t *image, size_t length,
                                  char *version, size_t version_size);

/*
 * Starts writing `image` (heap_caps_malloc'd; this takes it over and
 * frees it, whatever happens). Returns NULL once started, else why not:
 * a bad image, an update already running, no CAN bus.
 */
const char *rsu_update_start(uint8_t *image, size_t length);

/* True while an update is running. */
bool rsu_update_busy(void);

/* Safe from any task. */
void rsu_update_get_status(rsu_update_status_t *out);

const char *rsu_update_phase_name(rsu_update_phase_t phase);
