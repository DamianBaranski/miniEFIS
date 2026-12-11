#pragma once

#include "lvgl.h"

/*
 * Airspeed readout: IAS and TAS from the RSU (airspeed.h).
 *
 * A compact panel at the left of the horizon, the altitude panel's
 * mirror. Hidden until the RSU has been heard, so a unit without one
 * shows nothing; once it has, losing the airspeed shows as dashes in
 * amber rather than the panel quietly going away.
 *
 * Runs in the LVGL task, like every other widget.
 */

typedef enum {
    AIRSPEED_UNITS_KMH,         /* km/h */
    AIRSPEED_UNITS_KNOTS        /* kt */
} airspeed_units_t;

void airspeed_widget_create(lv_obj_t *parent);
void airspeed_widget_close(void);

void airspeed_widget_set_units(airspeed_units_t units);
