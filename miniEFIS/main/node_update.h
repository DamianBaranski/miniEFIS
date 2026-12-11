#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "miniefis/node_updater.h"

/*
 * Updating a node's firmware over the CAN bus, from the web page
 * (web_server.h), through the node's own bootloader: the RSU (node 3)
 * today, the EIU (nodes 4 and 5) once it has one.
 *
 * The sequence itself is the shared node_update::Updater
 * (../shared/include/miniefis/node_updater.h, host-tested in
 * ../shared/test); this runs it in a task of its own on the CAN driver
 * while the instruments keep running, and lets the page follow it.
 *
 * The image is the node's signed application, e.g. rsu_app_signed.bin.
 * The RSU only restarts into its bootloader below about 30 kt; above
 * that it refuses and nothing is touched. A node whose application does
 * not answer is caught by switching it off and on while the update waits
 * for it. An update cut short leaves the node in its bootloader, from
 * where it can simply be updated again. Whatever the node sends - for
 * the RSU airspeed and GPS - is gone for the few seconds it takes.
 */

typedef struct {
    bool busy;
    uint8_t node;                   /* of the last update */
    node_update::Phase phase;
    uint8_t percent;                /* through the image */
    uint32_t image_bytes;
    char image_version[32];         /* "1.2.0 (build)" of the image sent */
    char message[128];              /* what is happening, or what failed */
} node_update_status_t;

/* Largest image there can be room for: an STM32F103CB, 128 KB, less the
 * 8 KB bootloader. The node's bootloader says how much it really has. */
#define NODE_UPDATE_MAX_BYTES   (120 * 1024)

/* The device type a node must answer as, 0 if it has no bootloader. */
uint8_t node_update_device_type(uint8_t node);

/*
 * Starts writing `image` (malloc'd; this takes it over and frees it,
 * whatever happens) to `node`. Returns NULL once started, else why not:
 * a bad image, an update already running, no CAN bus.
 */
const char *node_update_start(uint8_t node, uint8_t *image, size_t length);

bool node_update_busy(void);

/* Safe from any task. */
void node_update_get_status(node_update_status_t *out);
