#include "airspeed_widget.h"
#include "airspeed.h"
#include "fonts.h"

#include <stdio.h>

/* 5 Hz, as the altitude panel: a needle does not twitch either. */
static const uint32_t UPDATE_PERIOD_MS = 200;

/* The altitude panel's size, mirrored. */
static const lv_coord_t PANEL_WIDTH = 128;
static const lv_coord_t PANEL_HEIGHT = 106;

static const lv_coord_t IAS_CAPTION_Y = 0;
static const lv_coord_t IAS_VALUE_Y = 18;
static const lv_coord_t TAS_CAPTION_Y = 47;
static const lv_coord_t TAS_VALUE_Y = 65;

static const uint32_t CAPTION_COLOUR = 0xB0C4D8;
static const uint32_t LOST_COLOUR = 0xFFD400;

static const float MS_TO_KNOTS = 1.943844f;
static const float MS_TO_KMH = 3.6f;

static lv_obj_t *s_panel = NULL;
static lv_obj_t *s_ias_label = NULL;
static lv_obj_t *s_tas_label = NULL;
static lv_timer_t *s_timer = NULL;

static airspeed_units_t s_units = AIRSPEED_UNITS_KMH;
static bool s_seen = false;

static lv_obj_t *make_caption(lv_obj_t *parent, const char *text, lv_coord_t y)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_obj_set_style_text_color(label, lv_color_hex(CAPTION_COLOUR), 0);
    lv_obj_set_style_text_font(label, FONT_SMALL, 0);
    lv_label_set_text(label, text);
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, 0, y);

    return label;
}

static lv_obj_t *make_value(lv_obj_t *parent, lv_coord_t y)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_set_style_text_font(label, FONT_LARGE, 0);
    lv_label_set_text(label, "---");
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, 0, y);

    return label;
}

static void show_speed(lv_obj_t *label, float speed_ms)
{
    char buffer[16];

    if(s_units == AIRSPEED_UNITS_KNOTS)
        snprintf(buffer, sizeof(buffer), "%d kt", (int)(speed_ms * MS_TO_KNOTS + 0.5f));
    else
        snprintf(buffer, sizeof(buffer), "%d km/h", (int)(speed_ms * MS_TO_KMH + 0.5f));

    lv_label_set_text(label, buffer);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
}

static void show_lost(lv_obj_t *label)
{
    lv_label_set_text(label, "---");
    lv_obj_set_style_text_color(label, lv_color_hex(LOST_COLOUR), 0);
}

static void update(lv_timer_t *timer)
{
    (void)timer;

    if(s_panel == NULL)
        return;

    const AirDataSample air = airspeed_sample();

    if(air.valid)
        s_seen = true;

    /* No RSU: stay out of the way. */
    if(!s_seen)
    {
        lv_obj_add_flag(s_panel, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    lv_obj_clear_flag(s_panel, LV_OBJ_FLAG_HIDDEN);

    if(!air.valid)
    {
        show_lost(s_ias_label);
        show_lost(s_tas_label);
        return;
    }

    show_speed(s_ias_label, air.indicated_ms);
    show_speed(s_tas_label, air.true_ms);
}

void airspeed_widget_create(lv_obj_t *parent)
{
    airspeed_widget_close();

    s_panel = lv_obj_create(parent);

    lv_obj_remove_style_all(s_panel);
    lv_obj_set_size(s_panel, PANEL_WIDTH, PANEL_HEIGHT);
    lv_obj_align(s_panel, LV_ALIGN_LEFT_MID, 10, 0);
    lv_obj_clear_flag(s_panel, LV_OBJ_FLAG_SCROLLABLE);
    /* Taps go through to the screen, for the double tap menu. */
    lv_obj_clear_flag(s_panel, LV_OBJ_FLAG_CLICKABLE);

    /* Opaque and square, as the altitude panel: cheap to draw. */
    lv_obj_set_style_bg_color(s_panel, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_panel, 0, 0);
    lv_obj_set_style_pad_all(s_panel, 8, 0);

    make_caption(s_panel, "IAS", IAS_CAPTION_Y);
    s_ias_label = make_value(s_panel, IAS_VALUE_Y);

    make_caption(s_panel, "TAS", TAS_CAPTION_Y);
    s_tas_label = make_value(s_panel, TAS_VALUE_Y);

    lv_obj_add_flag(s_panel, LV_OBJ_FLAG_HIDDEN);

    s_timer = lv_timer_create(update, UPDATE_PERIOD_MS, NULL);
}

void airspeed_widget_close(void)
{
    if(s_timer != NULL)
    {
        lv_timer_del(s_timer);
        s_timer = NULL;
    }

    if(s_panel != NULL)
    {
        lv_obj_del(s_panel);
        s_panel = NULL;
        s_ias_label = NULL;
        s_tas_label = NULL;
    }
}

void airspeed_widget_set_units(airspeed_units_t units)
{
    s_units = units;
}
