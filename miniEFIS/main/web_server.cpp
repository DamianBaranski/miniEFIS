#include "web_server.h"
#include "node_update.h"
#include "airspeed.h"
#include "navigation.h"
#include "app_settings.h"
#include "can_bus.h"
#include "crash_report.h"
#include "screen_manager.h"
#include "update_screen.h"
#include "magnetometer.h"
#include "route_store.h"
#include "web_log.h"

#include "board_pins.h"
#include "lvgl_port.h"
#include "diagnostics.h"

#include "esp_app_desc.h"
#include "esp_core_dump.h"
#include "esp_event.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_image_format.h"
#include "esp_ipc_isr.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_private/system_internal.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "web_server";

/* How long to try the network before opening our own access point. */
static const int64_t JOIN_TIMEOUT_US = 20 * 1000 * 1000;

/* Between attempts to join: soon while starting out, rarely once the
 * access point is up - each attempt scans, which takes the access point
 * off its channel for a moment. */
static const int64_t RETRY_US = 5 * 1000 * 1000;
static const int64_t FALLBACK_RETRY_US = 60 * 1000 * 1000;

/*
 * Below the IMU task (3), which shares core 0 with the Wi-Fi driver:
 * serving a page or writing an update must not hold up the sampling.
 */
static const int TASK_PRIORITY = 2;
static const int TASK_STACK_BYTES = 4096;
static const int SERVER_STACK_BYTES = 6144;

static const char *NVS_NAMESPACE = "wifi_dbg";

/* Uploads and log reads go through this, in PSRAM. One flash sector. */
static const size_t TRANSFER_BYTES = 4096;

/*
 * An update is written a 64 KB flash block at a time - one erase
 * command each - with a pause after each block in which the tasks held
 * up by it catch up and core 0's idle task gets to run.
 */
static const size_t WRITE_BLOCK_BYTES = 64 * 1024;
static const uint32_t BLOCK_PAUSE_MS = 30;

static TaskHandle_t s_task = NULL;

/* Set from other tasks, acted on by ours. */
static volatile bool s_wanted = false;
static volatile bool s_new_credentials = false;
static volatile bool s_sta_started = false;
static volatile bool s_attempting = false;

/* Our task's own. */
static bool s_initialised = false;
static bool s_running = false;
static bool s_fallback = false;         /* access point up */
static int64_t s_join_started_us = 0;
static int64_t s_last_attempt_us = 0;
static httpd_handle_t s_server = NULL;
static esp_netif_t *s_sta_netif = NULL;

static char s_ssid[33] = "";
static char s_password[65] = "";

static web_server_status_t s_status;
static portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;

/* ---- credentials ---------------------------------------------------------- */

/* The web page's, if it has saved any, otherwise menuconfig's. */
static void load_credentials(void)
{
    strlcpy(s_ssid, CONFIG_WIFI_DEBUG_SSID, sizeof(s_ssid));
    strlcpy(s_password, CONFIG_WIFI_DEBUG_PASSWORD, sizeof(s_password));

    nvs_handle_t handle;

    if(nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
        return;

    char ssid[sizeof(s_ssid)];
    char password[sizeof(s_password)];
    size_t ssid_length = sizeof(ssid);
    size_t password_length = sizeof(password);

    if(nvs_get_str(handle, "ssid", ssid, &ssid_length) == ESP_OK &&
       nvs_get_str(handle, "pass", password, &password_length) == ESP_OK)
    {
        strlcpy(s_ssid, ssid, sizeof(s_ssid));
        strlcpy(s_password, password, sizeof(s_password));
    }

    nvs_close(handle);
}

static esp_err_t save_credentials(const char *ssid, const char *password)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);

    if(err != ESP_OK)
        return err;

    err = nvs_set_str(handle, "ssid", ssid);

    if(err == ESP_OK)
        err = nvs_set_str(handle, "pass", password);

    if(err == ESP_OK)
        err = nvs_commit(handle);

    nvs_close(handle);

    return err;
}

/* Back to menuconfig's network, or none: the access point. */
static void forget_credentials(void)
{
    nvs_handle_t handle;

    if(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
        return;

    const esp_err_t err = nvs_erase_all(handle);

    if(err == ESP_OK)
        nvs_commit(handle);

    nvs_close(handle);

    if(err == ESP_OK)
        ESP_LOGI(TAG, "saved network forgotten");
}

/* ---- status --------------------------------------------------------------- */

static void status_update(void (*change)(web_server_status_t *status))
{
    portENTER_CRITICAL(&s_status_lock);
    change(&s_status);
    portEXIT_CRITICAL(&s_status_lock);
}

void web_server_get_status(web_server_status_t *status)
{
    portENTER_CRITICAL(&s_status_lock);
    *status = s_status;
    portEXIT_CRITICAL(&s_status_lock);
}

/* ---- the running image ---------------------------------------------------- */

/*
 * A freshly installed image boots on trial: unless it says it is good
 * before the next restart, the bootloader goes back to the old one.
 */
static void confirm_running_image(void)
{
    esp_ota_img_states_t state;

    if(esp_ota_get_state_partition(esp_ota_get_running_partition(), &state)
           != ESP_OK || state != ESP_OTA_IMG_PENDING_VERIFY)
        return;

    if(esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
        ESP_LOGI(TAG, "new firmware confirmed, no rollback");
}

/*
 * esp_restart(), without its race on this chip.
 *
 * ESP-IDF 5.2's esp_restart_noos() on the S3 turns the cache off - one
 * cache, shared by both cores - and only then stalls the other core. If
 * that core is running code or touching data in flash or PSRAM in
 * between, it takes a cache error, and the panic handler faults in turn
 * since everything it reads comes back 0xbad00bad. Most cores sit idle
 * in IRAM often enough not to notice; here LVGL keeps core 1 drawing
 * nearly all the time, and two restarts in six crashed this way.
 *
 * So core 1 is parked first, busy-waiting in a high priority interrupt
 * that runs from IRAM, and the reset done from here. esp_restart()'s
 * shutdown handlers are skipped, as a panic skips them: the reset that
 * follows puts the radio and every peripheral back to their defaults.
 */
static void restart(void)
{
    /* What the skipped shutdown handler would do: leave the network
     * cleanly rather than vanish from it. */
    esp_wifi_stop();

    vTaskSuspendAll();
    esp_ipc_isr_stall_other_cpu();
    esp_restart_noos();
}

/* Long enough for the reply to reach the browser; after a failed
 * update, also for the screen saying so to be read. */
static const uint64_t RESTART_DELAY_US = 1000 * 1000;
static const uint64_t UPDATE_FAILED_RESTART_US = 4000 * 1000;

static void restart_soon(uint64_t delay_us)
{
    static esp_timer_handle_t timer = NULL;

    if(timer == NULL)
    {
        const esp_timer_create_args_t args = {
            .callback = [](void *) { restart(); },
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "restart",
            .skip_unhandled_events = true,
        };

        if(esp_timer_create(&args, &timer) != ESP_OK)
            restart();
    }

    esp_timer_stop(timer);
    esp_timer_start_once(timer, delay_us);
}

/* ---- web page ------------------------------------------------------------- */

static const char PAGE[] = R"html(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark">
<title>MiniEFIS</title>
<link rel="icon" href="data:,">
<style>
:root{--black:#000;--surface:#12181f;--raised:#1b232c;--control:#2a3440;--line:#25303b;
--text:#e6edf3;--caption:#b0c4d8;--dim:#7d8a97;--green:#30d040;--amber:#ffd400;--red:#ff4040;--blue:#1987d1}
*{box-sizing:border-box}
html{background:var(--black)}
body{margin:0;color:var(--text);font:15px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
max-width:1180px;margin:0 auto;padding:0 16px 48px}
a{color:#6cb8f0}
:focus-visible{outline:2px solid var(--blue);outline-offset:2px}
button,input,select{font:inherit;color:var(--text)}
button{background:var(--control);border:1px solid #3a4756;border-radius:8px;padding:8px 16px;cursor:pointer}
button:hover{background:#34414f}
button:disabled{opacity:.45;cursor:default}
button.primary{background:var(--blue);border-color:var(--blue)}
button.primary:hover{background:#2596e2}
button.danger{border-color:#6a2a2a}
input[type=text],input[type=password],select{background:var(--raised);border:1px solid #3a4756;border-radius:8px;padding:8px 10px}
input[type=file]{max-width:100%}
.num{font-variant-numeric:tabular-nums}
.ok{color:var(--green)}.bad{color:#ffa040}.W{color:var(--amber)}.E{color:var(--red)}
.hint{color:var(--dim);font-size:14px;max-width:70ch}
h2{font-size:18px;font-weight:600;margin:28px 0 10px}
h3{font-size:15px;font-weight:600;margin:0 0 8px;color:var(--caption)}

/* header */
header{display:flex;align-items:baseline;gap:16px;flex-wrap:wrap;padding:18px 0 12px}
header h1{font-size:22px;font-weight:700;margin:0;letter-spacing:.01em}
header .meta{color:var(--dim);font-size:14px}
#offline{display:none;background:#3a1414;border:1px solid var(--red);color:#ffd0d0;border-radius:8px;padding:8px 12px;margin-bottom:12px}
body.offline #offline{display:block}

/* the annunciator panel: lit like the cockpit's */
#lamps{display:grid;grid-template-columns:repeat(8,1fr);gap:6px;padding:8px;background:#0a0d10;
border:1px solid var(--line);border-radius:10px}
.lamp{display:flex;align-items:center;justify-content:center;text-align:center;min-height:44px;padding:4px 6px;border-radius:5px;
font-size:12.5px;font-weight:700;letter-spacing:.06em;line-height:1.15;background:#151b21;color:#46515d;border:1px solid #1e262e}
.lamp.ok{background:#0d2412;color:var(--green);border-color:#1c5a27}
.lamp.caution{background:var(--amber);color:#000;border-color:var(--amber)}
.lamp.warning{background:var(--red);color:#fff;border-color:var(--red)}

/* tabs */
@media (max-width:760px){#lamps{grid-template-columns:repeat(4,1fr)}.lamp{font-size:11.5px;letter-spacing:.03em}}
nav{display:flex;gap:4px;margin:14px 0 4px;border-bottom:1px solid var(--line);overflow-x:auto;scrollbar-width:none}
nav a{padding:10px 14px;color:var(--caption);text-decoration:none;white-space:nowrap;border-bottom:3px solid transparent;margin-bottom:-1px}
nav a:hover{color:var(--text)}
nav a[aria-current=page]{color:var(--text);border-bottom-color:var(--blue)}
@media (max-width:520px){nav{flex-wrap:wrap;overflow:visible}nav a{padding:9px 10px;font-size:14px}body{padding:0 10px 40px}
.mirror .face{max-width:220px}}
section[data-tab]{display:none}
section[data-tab].shown{display:block}

/* status */
.status-grid{display:grid;grid-template-columns:minmax(0,1fr) 300px;gap:28px;align-items:start;margin-top:18px}
@media (max-width:760px){.status-grid{grid-template-columns:1fr}}
#readouts{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:18px 20px}
.readout .k{color:var(--caption);font-size:13px}
.readout .v{font-size:28px;font-weight:600;font-variant-numeric:tabular-nums;line-height:1.2}
.readout .s{color:var(--dim);font-size:13px;font-variant-numeric:tabular-nums}
.readout.off .v{color:#46515d}
#attention{list-style:none;padding:0;margin:0}
#attention li{padding:9px 12px;border-left:3px solid var(--amber);background:var(--surface);margin-bottom:6px;border-radius:0 6px 6px 0}
#attention li.warning{border-left-color:var(--red)}
#attention li.fine{border-left-color:var(--green)}
.mirror{text-align:center}
.mirror .face{width:100%;max-width:300px;aspect-ratio:1;border-radius:50%;background:#0a0d10;border:1px solid var(--line);
display:flex;align-items:center;justify-content:center;overflow:hidden;margin:0 auto 10px;color:var(--dim);font-size:14px}
.mirror img{width:100%;height:100%;display:block}
.mirror label{color:var(--caption);font-size:14px;margin-left:10px}
table{border-collapse:collapse;width:100%}
td,th{padding:6px 10px;border-bottom:1px solid var(--line);text-align:left;vertical-align:top}
th{color:var(--caption);font-weight:500;font-size:13px}
.tablewrap{overflow-x:auto}

/* route */
#drop{border:2px dashed #3a4756;border-radius:10px;padding:22px;text-align:center;color:var(--caption);cursor:pointer}
#drop.over{border-color:var(--blue);background:#0f1d29}
#routetable td,#routetable th{font-variant-numeric:tabular-nums}
#routetable tr.to td{color:#ff60d8}
#routetable button{padding:3px 10px;font-size:13px}

/* updates */
.updates{display:grid;grid-template-columns:1fr 1fr;gap:20px;margin-top:18px}
@media (max-width:760px){.updates{grid-template-columns:1fr}}
.panel{background:var(--surface);border:1px solid var(--line);border-radius:10px;padding:18px}
.panel h2{margin-top:0}
.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin:12px 0}
progress{width:100%;height:8px;appearance:none;-webkit-appearance:none;border:0;border-radius:4px;background:var(--control);margin-top:4px}
progress::-webkit-progress-bar{background:var(--control);border-radius:4px}
progress::-webkit-progress-value{background:var(--blue);border-radius:4px}
progress::-moz-progress-bar{background:var(--blue);border-radius:4px}
progress[hidden]{display:none}
input[type=file]::file-selector-button{background:var(--control);color:var(--text);border:1px solid #3a4756;border-radius:8px;
padding:7px 14px;margin-right:12px;cursor:pointer;font:inherit}
.result{min-height:1.4em;margin-top:8px}

/* charts */
#chartgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(340px,1fr));gap:10px}
.chart{background:#05080a;border:1px solid var(--line);border-radius:6px;padding:6px 8px}
.chart .t{color:var(--caption);font-size:12px;display:flex;justify-content:space-between;gap:8px}
.chart canvas{width:100%;height:150px;display:block}
.lg span{margin-left:10px;font:12px ui-monospace,monospace}
#compass{display:flex;gap:10px;flex-wrap:wrap}
#compass .chart{flex:1 1 300px;max-width:420px}
#compass canvas{height:auto;aspect-ratio:1}
.cs{font:12px ui-monospace,monospace;color:var(--caption);margin-top:4px;min-height:3.5em;white-space:pre-wrap}

/* diagnostics */
#log{background:#05080a;color:#cfe;font:12px ui-monospace,monospace;height:46vh;overflow:auto;white-space:pre-wrap;
padding:10px;margin:0;border:1px solid var(--line);border-radius:6px}
#can{font:12.5px ui-monospace,monospace}
#can tr.stale td{color:#56616d}
dl.facts{display:grid;grid-template-columns:max-content 1fr;gap:6px 18px;margin:0}
dl.facts dt{color:var(--caption)}
dl.facts dd{margin:0;font-variant-numeric:tabular-nums}
</style></head><body>
<header><h1>MiniEFIS</h1><span class="meta" id="meta">connecting...</span></header>
<div id="offline" role="status">The display is not answering. It may be restarting; this page reconnects by itself.</div>

<div id="lamps" aria-label="Annunciators">
<div class="lamp" id="L-ahrs">AHRS</div><div class="lamp" id="L-alt">ALT</div><div class="lamp" id="L-hdg">HDG</div>
<div class="lamp" id="L-air">AIRSPEED</div><div class="lamp" id="L-gps">GPS</div><div class="lamp" id="L-eng">ENGINE</div>
<div class="lamp" id="L-can">CAN BUS</div><div class="lamp" id="L-wifi">WI-FI</div>
</div>

<nav>
<a href="#status">Status</a><a href="#route">Route</a><a href="#charts">Charts</a>
<a href="#updates">Updates</a><a href="#diagnostics">Diagnostics</a><a href="#device">Device</a>
</nav>

<section data-tab="status">
<div class="status-grid">
<div>
<div id="readouts"></div>
<h2>Needs attention</h2>
<ul id="attention"><li class="fine">Waiting for the display...</li></ul>
<h2>Units on the bus</h2>
<div class="tablewrap"><table id="units"></table></div>
</div>
<div class="mirror">
<div class="face" id="face">The display's picture</div>
<button id="snap" onclick="snapshot()">Show the display</button>
<label><input type="checkbox" id="live"> keep updating</label>
</div>
</div>
</section>

<section data-tab="route">
<h2>Load a route</h2>
<div id="drop" tabindex="0" role="button">Drop a GPX file here, or click to choose one.
<br><span class="hint">The first route in the file is used, else its waypoints, else its track. Loading goes direct to the first waypoint.</span></div>
<input type="file" id="gpx" accept=".gpx" hidden>
<p class="result" id="gpxresult"></p>
<h2>Route <span class="hint" id="routestate"></span></h2>
<div class="tablewrap"><table id="routetable"></table></div>
<p><button class="danger" id="clearroute" onclick="clearRoute()">Clear route</button></p>
</section>

<section data-tab="charts">
<div class="row">Show the last
<select id="window"><option value="30">30 s</option><option value="60" selected>minute</option><option value="300">5 min</option></select>
<button id="pause" onclick="paused=!paused;this.textContent=paused?'Resume':'Pause'">Pause</button>
<span class="hint" id="telstate"></span></div>
<h2>Compass</h2>
<div id="compass">
<div class="chart"><div class="t"><span>Swing: the field in the horizontal plane, uT</span></div>
<canvas id="swing"></canvas><div class="cs" id="swingstate"></div></div>
<div class="chart"><div class="t"><span>Levelled field, live, uT (forward up)</span></div>
<canvas id="level"></canvas><div class="cs" id="levelstate"></div></div>
</div>
<h2>Sensors and filter</h2>
<div id="chartgrid"></div>
</section>

<section data-tab="updates">
<div class="updates">
<div class="panel">
<h2>This display</h2>
<p id="duversion" class="hint">...</p>
<div class="row"><input type="file" id="dufile" accept=".bin"></div>
<div class="row"><button class="primary" id="dubtn" onclick="duInstall()" disabled>Install on the display</button></div>
<progress id="duprogress" max="1" value="0" hidden></progress>
<p class="result" id="duresult"></p>
<p class="hint">Use <code>miniEFIS/build/miniefis.bin</code>. The display shows the update, then restarts into it.
If the new firmware does not come up, the next restart goes back to this one.</p>
</div>
<div class="panel">
<h2>Remote sensor unit</h2>
<p id="rsuversion" class="hint">...</p>
<div class="row"><input type="file" id="rsufile" accept=".bin"></div>
<div class="row"><button class="primary" id="rsubtn" onclick="rsuInstall()" disabled>Install on the RSU</button></div>
<progress id="rsuprogress" max="100" value="0" hidden></progress>
<p class="result" id="rsuresult"></p>
<p class="hint">Use <code>miniEFIS_rsu/build/rsu_app_signed.bin</code>. It goes over the CAN bus and takes a few seconds;
airspeed and GPS are gone meanwhile. On the ground only: the RSU refuses above about 30 kt.
If it does not answer, switch it off and on while the page waits.</p>
</div>
</div>
</section>

<section data-tab="diagnostics">
<h2>CAN bus <span class="hint" id="canstate"></span></h2>
<div class="tablewrap"><table id="can"></table></div>
<h2>Log</h2>
<div class="row"><label><input type="checkbox" id="follow" checked> Follow new lines</label>
<button onclick="logEl.textContent=''">Clear the view</button>
<a href="/log?from=0" download="miniefis-log.txt">Download the log</a></div>
<pre id="log"></pre>
<h2>After a crash</h2>
<dl class="facts"><dt>Last reset</dt><dd id="resetinfo">...</dd><dt>Memory free</dt><dd id="heapinfo">...</dd></dl>
<p><a href="/coredump">Download the core dump</a> <span class="hint">- for <code>idf.py coredump-info</code>, with the ELF of the firmware that crashed.</span></p>
<p class="hint">Live sensor plots on a PC: open Compass in the display's settings, then run
<code>python3 tools/sensor_plot.py --url http://<span class="host"></span></code>.</p>
</section>

<section data-tab="device">
<h2>Wi-Fi</h2>
<p id="wifiinfo">...</p>
<form id="wifiform" class="row">
<input type="text" name="ssid" placeholder="Network name" autocomplete="off" required>
<input type="password" name="password" placeholder="Password">
<button class="primary">Join this network</button>
</form>
<p class="result" id="wifiresult"></p>
<p class="hint">The display joins it now and remembers it. If it cannot, it opens its own network, MiniEFIS-..., with this page at http://192.168.4.1.</p>
<h2>Restart</h2>
<p><button class="danger" onclick="restart()">Restart the display</button></p>
<p class="hint">The instruments go dark for a few seconds and the gyro is measured again: keep the aircraft still.</p>
</section>

<script>
const $=id=>document.getElementById(id);
const esc=t=>String(t).replace(/[&<>"]/g,c=>'&#'+c.charCodeAt(0)+';');
function mark(ok,text){return '<span class="'+(ok?'ok':'bad')+'">'+text+'</span>';}
document.querySelectorAll('.host').forEach(e=>e.textContent=location.host);

/* ---- tabs: one at a time, each with its own address ---- */
const TABS=['status','route','charts','updates','diagnostics','device'];
let tab='status';
function showTab(){
  const t=location.hash.slice(1);tab=TABS.includes(t)?t:'status';
  document.querySelectorAll('section[data-tab]').forEach(s=>s.classList.toggle('shown',s.dataset.tab===tab));
  document.querySelectorAll('nav a').forEach(a=>{
    if(a.getAttribute('href')==='#'+tab)a.setAttribute('aria-current','page');else a.removeAttribute('aria-current');});
  wake();
}
window.addEventListener('hashchange',showTab);

/* ---- polling: each loop runs while it has a reason to ---- */
const loops=[];
function every(fn,ms){
  const l={fn,ms,timer:null};
  l.run=async()=>{clearTimeout(l.timer);let wait;
    try{wait=await fn();online();}catch(e){offline();wait=3000;}
    l.timer=setTimeout(l.run,wait||(typeof ms==='function'?ms():ms));};
  loops.push(l);l.run();return l;
}
function wake(){loops.forEach(l=>l.wakes&&l.wakes()&&l.run());}
async function json(url){const r=await fetch(url,{cache:'no-store'});if(!r.ok)throw new Error(r.status);return r.json();}
let failures=0;
function online(){failures=0;document.body.classList.remove('offline');}
function offline(){if(++failures>=2)document.body.classList.add('offline');}

/* ---- units: as the display is set ---- */
const S={now:null,can:null,status:null,node:null};
function aviation(){return S.now&&S.now.units==='aviation';}
function alt(m){return m===null?'---':aviation()?Math.round(m*3.28084)+' ft':Math.round(m)+' m';}
function vs(ms){return ms===null?'---':aviation()?(ms>=0?'+':'')+Math.round(ms*196.85/10)*10+' ft/min':(ms>=0?'+':'')+ms.toFixed(1)+' m/s';}
function speed(ms){return ms===null?'---':aviation()?Math.round(ms*1.94384)+' kt':Math.round(ms*3.6)+' km/h';}
function ago(s){return s<90?s+' s':s<5400?Math.round(s/60)+' min':(s/3600).toFixed(1)+' h';}
const NODE_NAMES={2:'GPS (RSU)',3:'Airspeed (RSU)',4:'Engine 1 (EIU)',5:'Engine 2 (EIU)'};
/* What a node's heartbeat state means, in its own terms. */
const NODE_STATES={2:['starting','running','no fix','receiver silent'],3:['starting','running','degraded','sensor fault'],
  4:['starting','running','degraded','fault'],5:['starting','running','degraded','fault']};
const nodeState=(n,s)=>(NODE_STATES[n]||NODE_STATES[4])[s]||'state '+s;
function node(n){return S.can&&S.can.nodes.find(x=>x.node===n);}

/* ---- annunciators ---- */
function lamp(id,state,text,why){const e=$('L-'+id);e.className='lamp'+(state?' '+state:'');e.textContent=text;e.title=why||'';}
function lamps(){
  const n=S.now,c=S.can,st=S.status;
  if(n){
    const A={fused:['ok','AHRS','Attitude and heading: all sensors in use'],gyro:['caution','GYRO ONLY','The accelerometer is not being used: limited accuracy'],
      cal:['caution','CAL HOLD STILL','Measuring the gyro: keep the unit still'],none:['warning','NO IMU','No attitude: the motion sensor does not answer']}[n.attitude];
    lamp('ahrs',...A);
    lamp('alt',n.alt_m===null?'caution':'ok',n.alt_m===null?'NO BARO':'ALT',n.alt_m===null?'No barometer reading':'Barometric altitude');
    lamp('hdg',n.hdg===null?'caution':'ok',n.hdg===null?'NO HDG':'HDG',n.hdg===null?'No heading: calibrate the compass in the settings':'Magnetic heading');
    const rsu=node(3);
    if(n.ias_ms!==null)lamp('air','ok','AIRSPEED','IAS and TAS from the RSU');
    else if(n.air_fault)lamp('air','warning','AIRSPEED FAULT','The RSU reports its pressure sensor faulty');
    else if(rsu&&rsu.fresh)lamp('air','caution','NO AIRSPEED','The RSU sends no usable pressure');
    else lamp('air','','AIRSPEED','No RSU on the bus');
    if(n.gps_fix===null)lamp('gps',node(2)&&node(2).fresh?'caution':'',node(2)&&node(2).fresh?'GPS SILENT':'GPS','No GPS fixes on the bus');
    else if(n.gps_fix>=3)lamp('gps','ok','GPS 3D','GPS fix'+(n.sats!==null?', '+n.sats+' satellites':''));
    else lamp('gps','caution',n.gps_fix===2?'GPS 2D':'NO GPS FIX','The GPS has no 3D fix'+(n.sats!==null?' ('+n.sats+' satellites)':''));
    const eiu=node(4);
    if(n.rpm!==null)lamp('eng','ok','ENGINE','Engine 1 data from the EIU');
    else lamp('eng',eiu&&eiu.fresh?'caution':'','ENGINE',eiu&&eiu.fresh?'The EIU sends no engine data':'No EIU on the bus');
  }
  if(c){const b=c.bus.state;
    lamp('can',b==='running'?(c.bus.frames_per_s?'ok':'caution'):b==='error passive'?'caution':'warning',
      b==='running'?'CAN BUS':b==='error passive'?'CAN ERRORS':'CAN '+b.toUpperCase(),
      b==='running'?c.bus.frames_per_s+' frames/s':'Check the wiring, termination and ground');}
  if(st){const r=st.rssi;lamp('wifi',!r||r>-80?'ok':r>-88?'caution':'warning',!r||r>-80?'WI-FI':'WI-FI WEAK',
    st.network+(r?', '+r+' dBm':''));}
}

/* ---- status view ---- */
function readout(k,v,s,on){return '<div class="readout'+(on?'':' off')+'"><div class="k">'+k+'</div><div class="v">'+v+'</div>'+(s?'<div class="s">'+s+'</div>':'')+'</div>';}
function drawStatus(){
  const n=S.now;if(!n)return;
  const deg=x=>x===null?'---':Math.round(x)+'°';
  const fix={0:'no fix',2:'2D fix',3:'3D fix',4:'3D, SBAS',5:'RTK'};
  let h=readout('Bank',n.roll===null?'---':Math.abs(n.roll).toFixed(0)+'° '+(n.roll<0?'left':n.roll>0?'right':''),'',n.roll!==null)+
    readout('Pitch',n.pitch===null?'---':Math.abs(n.pitch).toFixed(0)+'° '+(n.pitch<0?'down':n.pitch>0?'up':''),'',n.pitch!==null)+
    readout('Heading',deg(n.hdg),'magnetic',n.hdg!==null)+
    readout('Altitude',alt(n.alt_m),'QNH '+n.qnh_hpa.toFixed(0)+' hPa',n.alt_m!==null)+
    readout('Vertical speed',vs(n.vs_ms),'',n.vs_ms!==null)+
    readout('Airspeed',speed(n.ias_ms),n.tas_ms===null?'':'TAS '+speed(n.tas_ms),n.ias_ms!==null)+
    readout('GPS',n.gps_fix===null?'---':fix[n.gps_fix]||'fix '+n.gps_fix,
      n.gps_fix===null?'':(n.sats!==null?n.sats+' satellites':'')+(n.gs_ms!==null&&n.gps_fix>=2?', '+speed(n.gs_ms)+' over the ground':''),n.gps_fix!==null&&n.gps_fix>=2);
  if(n.rpm!==null)h+=readout('Engine',n.rpm+' rpm','',true);
  $('readouts').innerHTML=h;
  drawAttention();drawUnits();
}
function drawAttention(){
  const n=S.now,c=S.can,st=S.status,items=[];
  const add=(level,text)=>items.push('<li class="'+level+'">'+text+'</li>');
  if(n){
    if(n.attitude==='none')add('warning','No attitude: the motion sensor does not answer. Restart the display; if it stays, check the board.');
    if(n.attitude==='cal')add('caution','Measuring the gyro. Keep the unit still for a few seconds.');
    if(n.attitude==='gyro')add('caution','Flying on the gyro only: the accelerometer reading is not believed right now.');
    if(n.hdg===null&&n.attitude!=='none')add('caution','No heading. Calibrate the compass: on the display, Settings, Compass.');
    if(n.air_fault)add('warning','The RSU reports its airspeed sensor faulty. Check the pressure sensor, its wiring and its 5 V supply.');
    const rsu=node(3);
    if(rsu&&rsu.fresh&&rsu.state===0)add('caution','The RSU is in its bootloader. Install its firmware under Updates.');
    if(n.gps_fix===0)add('caution','The GPS has no fix yet. It needs a clear view of the sky.');
  }
  if(c&&c.bus.state!=='running')add('warning','The CAN bus is '+esc(c.bus.state)+'. Check the wiring, the 120 ohm terminations and the ground.');
  if(c&&c.bus.state==='running'&&!c.nodes.length)add('caution','Nothing is talking on the CAN bus. Check that the RSU is powered and connected.');
  if(st&&st.rssi&&st.rssi<-80)add('caution','The Wi-Fi signal is weak ('+st.rssi+' dBm): updates may be slow.');
  $('attention').innerHTML=items.length?items.join(''):'<li class="fine">Everything is working.</li>';
}
function drawUnits(){
  const c=S.can,st=S.status;if(!st)return;
  let h='<tr><th>Unit</th><th>State</th><th>Firmware</th><th>Running for</th></tr>'+
    '<tr><td>Display (DU)</td><td class="ok">running</td><td class="num">'+esc(st.version)+'</td><td class="num">'+ago(st.uptime_s)+'</td></tr>';
  if(c)for(const x of c.nodes){
    const name=NODE_NAMES[x.node]||'Node '+x.node,state=x.fresh?(x.state===0?'in its bootloader':nodeState(x.node,x.state)):'not heard';
    h+='<tr><td>'+name+'</td><td class="'+(x.fresh&&x.state===1?'ok':'bad')+'">'+state+'</td><td class="num">'+esc(x.fw)+
      '</td><td class="num">'+(x.fresh?ago(x.uptime_s):'')+'</td></tr>';}
  $('units').innerHTML=h;
}
let snapping=false;
function snapshot(){
  if(snapping)return;snapping=true;$('snap').disabled=true;$('snap').textContent='Loading...';
  const img=new Image();
  img.onload=()=>{const f=$('face');f.textContent='';f.appendChild(img);done();};
  img.onerror=()=>{$('face').textContent='No picture: the display did not answer.';done();};
  img.alt='What the display shows now';
  img.src='/screenshot.bmp?t='+Date.now();
  function done(){snapping=false;$('snap').disabled=false;$('snap').textContent='Show the display';
    if($('live').checked&&tab==='status')setTimeout(snapshot,3000);}
}
$('live').onchange=()=>{if($('live').checked)snapshot();};

every(async()=>{S.now=await json('/now');lamps();if(tab==='status')drawStatus();},()=>tab==='status'?1000:2500).wakes=()=>tab==='status';
every(async()=>{S.can=await json('/can');lamps();if(tab==='diagnostics')drawCan(S.can);if(tab==='status'){drawUnits();drawAttention();}},
  ()=>tab==='diagnostics'?1000:2500).wakes=()=>tab==='diagnostics';
let lastUptime=0;
every(async()=>{
  const s=await json('/status');
  if(s.uptime_s<lastUptime){from=0;partial='';line('--- restarted ---\n');}
  lastUptime=s.uptime_s;S.status=s;
  $('meta').textContent=s.version+', running for '+ago(s.uptime_s);
  $('duversion').textContent='Running '+s.version+', built '+s.built+', from slot '+s.partition+'.';
  $('wifiinfo').textContent=s.network.startsWith('access point')?'No network joined: the display has opened its own, '+s.network.replace('access point ','')+'.':
    'Connected to '+s.network.replace(/ (\d+\.\d+\.\d+\.\d+)$/,' as $1')+(s.rssi?', signal '+s.rssi+' dBm ('+(s.rssi>-67?'good':s.rssi>-80?'fair':'weak')+').':'.');
  $('resetinfo').textContent=s.reset.replace(/\n/g,', ');
  $('heapinfo').textContent=Math.round(s.heap_internal/1024)+' KB internal, '+Math.round(s.heap_psram/1024)+' KB PSRAM';
  lamps();if(tab==='status')drawUnits();
},5000);

/* ---- route ---- */
const NM=1852;
function drawRoute(r){
  const g=r.guidance,f=(v,d)=>v===null?'-':v.toFixed(d);
  $('routestate').textContent=!r.count?'':(r.fix?'GPS fix':'no GPS fix')+(r.active>=0?', '+(r.direct?'direct ':'')+'to '+r.wpts[r.active].name:'')+
    (g?', '+f(g.dist_m/NM,1)+' NM at '+f(g.brg_deg,0)+'°, off track '+f(Math.abs(g.xte_m)/NM,2)+' NM '+(g.xte_m>0?'right':'left')+
      (g.vdev_m!==null?', '+f(Math.abs(g.vdev_m),0)+' m '+(g.vdev_m>0?'above':'below')+' the path':''):'');
  let h=r.count?'<tr><th>#</th><th>Waypoint</th><th>Latitude</th><th>Longitude</th><th>Elevation</th><th>Leg</th><th>NM</th><th></th></tr>':
    '<tr><td class="hint">No route loaded.</td></tr>';
  r.wpts.forEach((w,i)=>{
    h+='<tr'+(i===r.active?' class="to"':'')+'><td>'+(i+1)+'</td><td>'+esc(w.name)+'</td><td>'+w.lat.toFixed(5)+'</td><td>'+w.lon.toFixed(5)+
      '</td><td>'+(w.ele_m===null?'-':alt(w.ele_m))+'</td><td>'+f(w.leg_deg,0)+'</td><td>'+(w.leg_m===null?'-':(w.leg_m/NM).toFixed(1))+
      '</td><td><button onclick="direct('+i+')">Fly direct</button></td></tr>';});
  $('routetable').innerHTML=h;$('clearroute').hidden=!r.count;
}
const routeLoop=every(async()=>{if(tab!=='route')return 10000;drawRoute(await json('/route'));},2000);
routeLoop.wakes=()=>tab==='route';
async function loadGpx(file){
  const out=$('gpxresult');
  if(!file)return;
  if(!/\.gpx$/i.test(file.name)){out.innerHTML=mark(false,esc(file.name)+' is not a GPX file.');return;}
  out.textContent='Loading '+file.name+'...';
  try{const r=await fetch('/route',{method:'POST',body:file});out.innerHTML=mark(r.ok,esc(await r.text()));}
  catch(e){out.innerHTML=mark(false,'The display did not answer. Try again.');}
  routeLoop.run();
}
async function clearRoute(){if(!confirm('Clear the route from the display?'))return;await fetch('/route',{method:'DELETE'});routeLoop.run();}
async function direct(i){await fetch('/route/direct?wpt='+i,{method:'POST'});routeLoop.run();}
const drop=$('drop');
drop.onclick=()=>$('gpx').click();
drop.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();$('gpx').click();}};
$('gpx').onchange=()=>loadGpx($('gpx').files[0]);
drop.ondragover=e=>{e.preventDefault();drop.classList.add('over');};
drop.ondragleave=()=>drop.classList.remove('over');
drop.ondrop=e=>{e.preventDefault();drop.classList.remove('over');loadGpx(e.dataTransfer.files[0]);};

/* ---- updates ---- */
async function head(file,n){return new Uint8Array(await file.slice(0,n).arrayBuffer());}
$('dufile').onchange=async()=>{
  const f=$('dufile').files[0],out=$('duresult');$('dubtn').disabled=true;out.textContent='';if(!f)return;
  const b=await head(f,1);
  if(b[0]!==0xE9){out.innerHTML=mark(false,esc(f.name)+' is not firmware for the display. Choose miniefis.bin.');return;}
  out.textContent=f.name+', '+Math.round(f.size/1024)+' KB: ready to install.';$('dubtn').disabled=false;
};
function duInstall(){
  const f=$('dufile').files[0];if(!f)return;
  if(!confirm('Install '+f.name+' on the display? The instruments go dark until it has restarted.'))return;
  const x=new XMLHttpRequest(),out=$('duresult');$('dubtn').disabled=true;
  $('duprogress').hidden=false;
  x.upload.onprogress=e=>$('duprogress').value=e.loaded/e.total;
  x.onload=()=>{out.innerHTML=mark(x.status===200,esc(x.responseText));};
  x.onerror=()=>{out.innerHTML=mark(false,'The upload was cut off. Check the Wi-Fi and try again.');$('dubtn').disabled=false;};
  out.textContent='Sending...';x.open('POST','/update');x.send(f);
}
$('rsufile').onchange=async()=>{
  const f=$('rsufile').files[0],out=$('rsuresult');$('rsubtn').disabled=true;out.textContent='';if(!f)return;
  const b=await head(f,0x124),dv=new DataView(b.buffer);
  if(b.length<0x124||dv.getUint32(0x100,true)!==0x5346454D){out.innerHTML=mark(false,esc(f.name)+' is not firmware for a CAN unit. Choose rsu_app_signed.bin.');return;}
  if(b[0x106]!==3){out.innerHTML=mark(false,esc(f.name)+' is for another unit (device type '+b[0x106]+'), not the RSU.');return;}
  if(dv.getUint32(0x108,true)===0){out.innerHTML=mark(false,esc(f.name)+' is not signed. Choose rsu_app_signed.bin, not rsu_app.bin.');return;}
  out.textContent=f.name+', version '+b[0x110]+'.'+b[0x111]+'.'+b[0x112]+': ready to install.';$('rsubtn').disabled=false;
};
async function rsuInstall(){
  const f=$('rsufile').files[0],out=$('rsuresult');if(!f)return;
  if(!confirm('Install '+f.name+' on the RSU? Airspeed and GPS are gone until it is done.'))return;
  $('rsubtn').disabled=true;out.textContent='Sending...';
  try{const r=await fetch('/node/update?node=3',{method:'POST',body:f});
    if(!r.ok){out.innerHTML=mark(false,esc(await r.text()));$('rsubtn').disabled=false;return;}}
  catch(e){out.innerHTML=mark(false,'The display did not answer. Try again.');$('rsubtn').disabled=false;return;}
  nodeLoop.run();
}
const PHASE={waiting:'Waiting for the RSU',erasing:'Erasing',writing:'Writing',verifying:'Checking',starting:'Starting it',done:'Installed',failed:'Not installed'};
const nodeLoop=every(async()=>{
  const a=await json('/node?node=3');S.node=a;
  $('rsuversion').textContent=a.unit?(a.unit.fresh?(a.unit.state===0?'In its bootloader, version ':'Running firmware ')+a.unit.fw+'.':'Not heard on the bus lately.'):
    'No RSU on the bus.';
  $('rsuprogress').value=a.percent;$('rsuprogress').hidden=a.phase==='idle';
  if(a.phase!=='idle')$('rsuresult').innerHTML=mark(a.phase!=='failed',(PHASE[a.phase]||a.phase)+(a.message?': '+esc(a.message):''));
  if(!a.busy&&$('rsufile').files[0]&&a.phase!=='waiting')$('rsubtn').disabled=false;
  return a.busy?500:(tab==='updates'?3000:10000);
},3000);
nodeLoop.wakes=()=>tab==='updates';

/* ---- device ---- */
$('wifiform').onsubmit=async e=>{
  e.preventDefault();const out=$('wifiresult'),body=new URLSearchParams(new FormData(e.target));
  if(!confirm('Join '+body.get('ssid')+'? If the display moves to that network, this page loses it: find the new address on the display, Settings, Wi-Fi.'))return;
  try{const r=await fetch('/wifi',{method:'POST',body});out.innerHTML=mark(r.ok,esc((await r.text()).replace(/<[^>]*>/g,'').replace(/back$/,'')));}
  catch(e){out.innerHTML=mark(true,'Sent. The display is changing networks.');}
};
function restart(){if(confirm('Restart the display now?'))fetch('/restart',{method:'POST'}).then(()=>{document.body.classList.add('offline');});}

/* ---- log ---- */
const logEl=$('log');
let from=0,partial='';
function line(t){
  t=t.replace(/\x1b\[[0-9;]*m/g,'');
  const s=document.createElement('span');
  if(/^W \(/.test(t))s.className='W';
  if(/^E \(/.test(t))s.className='E';
  s.textContent=t;logEl.appendChild(s);
}
every(async()=>{
  const r=await fetch('/log?from='+from,{cache:'no-store'});
  const next=parseInt(r.headers.get('X-Log-Next'));
  const text=partial+await r.text();
  const lines=text.split('\n');partial=lines.pop();
  for(const l of lines)line(l+'\n');
  while(logEl.childNodes.length>3000)logEl.removeChild(logEl.firstChild);
  if($('follow').checked)logEl.scrollTop=logEl.scrollHeight;
  const more=next-from>=4000;from=next;
  return more?50:(tab==='diagnostics'?1000:3000);
},1000);

/* ---- CAN bus, for diagnostics ---- */
function drawCan(c){
  const b=c.bus;
  $('canstate').innerHTML=mark(b.state==='running',b.state)+', '+(b.bitrate/1000)+' kbit/s, '+b.frames_per_s+' frames/s, '+
    b.frames+' in all; unknown '+b.unknown+', bad length '+b.bad_length+', '+mark(!b.bus_errors,'errors '+b.bus_errors)+
    ', lost '+b.rx_lost+', bus off '+b.bus_off+', error counters TX '+b.tec+' RX '+b.rec;
  let h='<tr><th>ID</th><th>Message</th><th>From</th><th>Age</th><th>Count</th><th>Values</th></tr>';
  for(const m of c.msgs){
    const age=m.age_ms===null?'never':m.age_ms<10000?m.age_ms+' ms':(m.age_ms/1000).toFixed(0)+' s';
    let v=Object.entries(m.v).map(([k,x])=>k+' '+(x===null?'---':x)).join('  ');
    if(m.name==='GPS_TIME'&&m.count&&(m.v.flags&1))v+='  '+new Date(m.v.utc_s*1000+m.v.ms).toISOString();
    h+='<tr class="'+(m.fresh?'':'stale')+'"><td>0x'+m.id.toString(16).toUpperCase().padStart(3,'0')+'</td><td>'+m.name+'</td><td>'+m.from+
      '</td><td>'+(m.count?mark(m.fresh,age):age)+'</td><td>'+m.count+'</td><td>'+(m.count?v:'')+'</td></tr>';
  }
  $('can').innerHTML=h;
}

/* ---- charts: the $TEL / $SYS telemetry, drawn on canvases ---- */
const CHARTS=[
 ['Attitude, deg','TEL',[['roll_deg','roll','#4af'],['pitch_deg','pitch','#fa4']]],
 ['Heading, deg','TEL',[['hdg_deg','heading','#fff']],0,360],
 ['Rates, bias removed, deg/s','TEL',[['p_dps','p','#f66'],['q_dps','q','#6f6'],['r_dps','r','#6af']]],
 ['Acceleration, body, g','TEL',[['ax_g','x','#f66'],['ay_g','y','#6f6'],['az_g','z','#6af']]],
 ['Accelerometer weight (1 = full)','TEL',[['accel_trust','trust','#6f6']],0,1],
 ['Filter uncertainty, deg','TEL',[['tilt_sd_deg','tilt sd','#fa4'],['hdg_sd_deg','heading sd','#f6f']]],
 ['Turn rate deg/s, slip deg','TEL',[['turn_dps','turn','#ff6'],['slip_deg','slip','#6ff']]],
 ['Gyro bias, deg/s','TEL',[['bias_x_dps','x','#f66'],['bias_y_dps','y','#6f6'],['bias_z_dps','z','#6af']]],
 ['Altitude, m','TEL',[['alt_m','altitude','#fff']]],
 ['Vertical speed, m/s','TEL',[['vs_ms','v/s','#6f6']]],
 ['Airspeed from the RSU, m/s','TEL',[['ias_ms','IAS','#6af'],['tas_ms','TAS','#fa4']]],
 ['Magnetic field, body, uT','TEL',[['mf_ut','fwd','#f66'],['mr_ut','right','#6f6'],['md_ut','down','#6af'],['b_ut','|B|','#fff']]],
 ['Pressure, Pa','TEL',[['p_pa','pressure','#ccc']]],
 ['Field strength uT, dip deg','TEL',[['b_ut','|B|','#fff'],['dip_deg','dip','#f6f']]],
 ['Heading: filter, and each magnetometer sample, deg','TEL',[['hdg_deg','filter','#fff'],['maghdg_deg','sample','#fa4']],0,360],
 ['Display: fps, draw ms','SYS',[['fps','fps','#6f6'],['draw_ms','draw','#fa4'],['frame_ms','frame','#f66']]],
 ['IMU interval, ms','SYS',[['dt_min_ms','min','#6af'],['dt_max_ms','max','#f66']]],
 ['Attitude jitter, peak to peak over 1 s, deg','SYS',[['roll_pp_deg','roll','#4af'],['pitch_pp_deg','pitch','#fa4']]],
 ['Internal heap, KB','SYS',[['heap_kb','free','#6f6'],['heap_min_kb','least','#f66']]]
];
const tel={cols:{},rows:{TEL:[],SYS:[]}};
let tpos=0,tpartial='',paused=false;
const charts=CHARTS.map(([title,src,series,min,max])=>{
  const d=document.createElement('div');d.className='chart';
  d.innerHTML='<div class="t"><span>'+title+'</span><span class="lg"></span></div><canvas></canvas>';
  document.getElementById('chartgrid').appendChild(d);
  return {src,series,min,max,canvas:d.querySelector('canvas'),legend:d.querySelector('.lg')};
});
function telLine(l){
  const star=l.lastIndexOf('*');if(l[0]!=='$'||star<0)return;
  const f=l.slice(1,star).split(',');const name=f[0];
  if(name.endsWith('H')){tel.cols[name.slice(0,-1)]=f.slice(2);return;}
  const cols=tel.cols[name];if(!cols||cols.length!==f.length-1)return;
  const row={};cols.forEach((c,i)=>row[c]=parseFloat(f[i+1]));
  if(name==='TEL')level(row);
  const rows=tel.rows[name];if(!rows)return;
  if(rows.length&&row.t_ms<rows[rows.length-1].t_ms)rows.length=0; /* restarted */
  rows.push(row);
  const keep=row.t_ms-310000;while(rows.length&&rows[0].t_ms<keep)rows.shift();
}
/* The calibrated field turned into the level frame with the attitude,
   as the filter does it: forward and right along the horizon, down. */
function level(r){
  const R=Math.PI/180,sr=Math.sin(r.roll_deg*R),cr=Math.cos(r.roll_deg*R);
  const sp=Math.sin(r.pitch_deg*R),cp=Math.cos(r.pitch_deg*R);
  const x=r.mf_ut,y=r.mr_ut,z=r.md_ut;
  r.lf_ut=x*cp+(y*sr+z*cr)*sp;r.lr_ut=y*cr-z*sr;r.ld_ut=-x*sp+(y*sr+z*cr)*cp;
  const h=Math.hypot(r.lf_ut,r.lr_ut);
  r.dip_deg=Math.atan2(r.ld_ut,h)/R;
  let hd=Math.atan2(-r.lr_ut,r.lf_ut)/R;r.maghdg_deg=hd<0?hd+360:hd;
}
/* A square plot of points: scale to fit, equal axes, origin cross. */
function plane(cv,pts,extra){
  const dpr=window.devicePixelRatio||1,w=cv.clientWidth*dpr,h=cv.clientWidth*dpr;
  if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;}
  const g=cv.getContext('2d');g.clearRect(0,0,w,h);
  let reach=extra.reach||1;
  for(const [a,b] of pts)reach=Math.max(reach,Math.abs(a),Math.abs(b));
  reach*=1.15;const s=w/2/reach,X=a=>w/2+a*s,Y=b=>h/2-b*s;
  g.strokeStyle='#334';g.lineWidth=dpr;
  g.beginPath();g.moveTo(0,h/2);g.lineTo(w,h/2);g.moveTo(w/2,0);g.lineTo(w/2,h);g.stroke();
  g.fillStyle='#667';g.font=(10*dpr)+'px monospace';
  g.fillText('+'+reach.toFixed(0),w-40*dpr,h/2-4*dpr);g.fillText('+'+reach.toFixed(0),w/2+4*dpr,12*dpr);
  g.fillStyle='#8af';
  for(const [a,b] of pts)g.fillRect(X(a)-1.5*dpr,Y(b)-1.5*dpr,3*dpr,3*dpr);
  return {g,X,Y,s,dpr};
}
function ellipse(p,cx,cy,ax,ay,colour){
  p.g.strokeStyle=colour;p.g.lineWidth=2*p.dpr;p.g.beginPath();
  p.g.ellipse(p.X(cx),p.Y(cy),ax*p.s,ay*p.s,0,0,2*Math.PI);p.g.stroke();
}
function cross(p,x,y,colour){
  p.g.strokeStyle=colour;p.g.lineWidth=2*p.dpr;const d=6*p.dpr;p.g.beginPath();
  p.g.moveTo(p.X(x)-d,p.Y(y));p.g.lineTo(p.X(x)+d,p.Y(y));
  p.g.moveTo(p.X(x),p.Y(y)-d);p.g.lineTo(p.X(x),p.Y(y)+d);p.g.stroke();
}
function mark(ok,text){return '<span class="'+(ok?'ok':'bad')+'">'+text+'</span>';}
let compassInfo=null;
function drawLevel(){
  const rows=tel.rows.TEL;if(!rows.length)return;
  const span=parseFloat(document.getElementById('window').value)*1000;
  const t0=rows[rows.length-1].t_ms-span;
  const pts=rows.filter(r=>r.t_ms>=t0&&isFinite(r.lf_ut)).map(r=>[r.lr_ut,r.lf_ut]);
  const dip=compassInfo?compassInfo.limits.dip:67, expect=50*Math.cos(dip*Math.PI/180);
  const p=plane(document.getElementById('level'),pts,{reach:expect});
  ellipse(p,0,0,expect,expect,'#4a4');
  if(pts.length){
    let cx=0,cy=0;for(const [a,b] of pts){cx+=a;cy+=b;}cx/=pts.length;cy/=pts.length;
    cross(p,0,0,'#556');cross(p,cx,cy,'#fa4');
    const last=rows[rows.length-1];
    document.getElementById('levelstate').innerHTML=
      'Turn the unit round: the dots should follow the green circle, centred on the cross.\n'+
      'centre of the dots '+cx.toFixed(1)+', '+cy.toFixed(1)+' uT (orange) - off centre is heading error\n'+
      'now: |H| '+Math.hypot(last.lf_ut,last.lr_ut).toFixed(1)+' uT, dip '+last.dip_deg.toFixed(1)+
      ' deg (expected '+dip+'), heading from this sample '+last.maghdg_deg.toFixed(0);
  }else document.getElementById('levelstate').textContent='no calibrated magnetometer readings';
}
function drawSwing(c){
  const st=document.getElementById('swingstate');
  if(!c.present){st.textContent='No magnetometer fitted.';plane(document.getElementById('swing'),[],{});return;}
  if(!c.calibrating){
    plane(document.getElementById('swing'),[],{});
    const s=c.saved;
    st.innerHTML='No swing in progress - start one on the unit: Settings, Calibrate.\n'+
      (s.valid?'Saved: field '+s.field.toFixed(1)+' uT, offset '+s.offset.map(v=>v.toFixed(1)).join(' ')+
       ' uT, scale '+s.scale.map(v=>v.toFixed(3)).join(' '):'Not calibrated.');
    return;}
  const pr=c.progress,L=c.limits,pts=c.points||[];
  const p=plane(document.getElementById('swing'),pts,{});
  if(c.fit){ellipse(p,c.fit.cu,c.fit.cv,c.fit.au,c.fit.av,'#fd0');cross(p,c.fit.cu,c.fit.cv,'#fd0');}
  cross(p,0,0,'#556');
  st.innerHTML=(pr.ready?mark(true,'READY - save it on the unit'):'turning...')+'\n'+
    mark(pr.coverage>=L.coverage,'circle '+(pr.coverage*100).toFixed(0)+'% (needs '+(L.coverage*100).toFixed(0)+')')+'  '+
    mark(pr.tilt<=L.tilt,'tilt '+pr.tilt.toFixed(1)+' deg (max '+L.tilt+')')+'  '+
    mark(pr.fit_error<=L.fit_error,'fit error '+(pr.fit_error*100).toFixed(1)+'% (max '+(L.fit_error*100).toFixed(0)+')')+'\n'+
    'samples '+pr.samples+', horizontal field '+pr.radius.toFixed(1)+' uT'+
    (c.fit?', hard iron in the plane '+c.fit.cu.toFixed(1)+', '+c.fit.cv.toFixed(1)+' uT (yellow cross)':'');
}
const compassLoop=every(async()=>{
  if(tab!=='charts')return 5000;
  compassInfo=await json('/compass');
  if(!paused)drawSwing(compassInfo);
  return compassInfo.calibrating?700:3000;
},3000);
compassLoop.wakes=()=>tab==='charts';
function draw(c){
  const cv=c.canvas,dpr=window.devicePixelRatio||1;
  const w=cv.clientWidth*dpr,h=cv.clientHeight*dpr;
  if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;}
  const g=cv.getContext('2d');g.clearRect(0,0,w,h);
  const rows=tel.rows[c.src];if(!rows.length)return;
  const span=parseFloat(document.getElementById('window').value)*1000;
  const t1=rows[rows.length-1].t_ms,t0=t1-span;
  const vis=rows.filter(r=>r.t_ms>=t0);
  let lo=c.min,hi=c.max;
  if(lo===undefined){lo=Infinity;hi=-Infinity;
    for(const r of vis)for(const [k] of c.series){const v=r[k];if(isFinite(v)){if(v<lo)lo=v;if(v>hi)hi=v;}}
    if(!isFinite(lo)){lo=0;hi=1;}
    const pad=(hi-lo)*0.1||Math.max(Math.abs(hi)*0.05,0.5);lo-=pad;hi+=pad;}
  const X=t=>(t-t0)/span*(w-50*dpr)+46*dpr, Y=v=>h-4*dpr-(v-lo)/(hi-lo)*(h-8*dpr);
  g.font=(10*dpr)+'px monospace';g.fillStyle='#667';g.strokeStyle='#223';
  for(let i=0;i<=4;i++){const v=lo+(hi-lo)*i/4,y=Y(v);
    g.beginPath();g.moveTo(46*dpr,y);g.lineTo(w,y);g.stroke();
    g.fillText(Math.abs(hi-lo)<10?v.toFixed(2):v.toFixed(0),2,
               Math.min(Math.max(y+3*dpr,10*dpr),h-2*dpr));}
  g.lineWidth=1.5*dpr;
  let legend='';
  for(const [k,label,colour] of c.series){
    g.strokeStyle=colour;g.beginPath();let up=false;
    for(const r of vis){const v=r[k];
      if(!isFinite(v)){up=false;continue;}
      if(up)g.lineTo(X(r.t_ms),Y(v));else{g.moveTo(X(r.t_ms),Y(v));up=true;}}
    g.stroke();
    const last=vis.length?vis[vis.length-1][k]:NaN;
    legend+='<span style="color:'+colour+'">'+label+' '+(isFinite(last)?last.toFixed(2):'---')+'</span>';
  }
  c.legend.innerHTML=legend;
}
every(async()=>{
    const r=await fetch('/telemetry?from='+tpos,{cache:'no-store'});
    const next=r.headers.get('X-Log-Next');
    const text=tpartial+await r.text();
    const lines=text.split('\n');tpartial=lines.pop();
    for(const l of lines)telLine(l.trim());
    const more=parseInt(next)-parseInt(tpos)>=4000;
    tpos=next;
    const n=tel.rows.TEL.length;
    document.getElementById('telstate').textContent=n?'':'Waiting for the first readings...';
    if(!paused&&tab==='charts'){charts.forEach(draw);drawLevel();}
    return more?20:(tab==='charts'?300:1500);
},300);

document.getElementById('window').onchange=()=>charts.forEach(draw);
document.getElementById('window').onchange=()=>charts.forEach(draw);
showTab();
</script></body></html>
)html";

static esp_err_t handle_page(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, PAGE, sizeof(PAGE) - 1);
}

/* ---- status --------------------------------------------------------------- */

/* A JSON string body: quotes, backslashes and control characters. */
static void json_escape(const char *text, char *out, size_t size)
{
    size_t used = 0;

    for(; *text != '\0' && used + 7 < size; text++)
    {
        const unsigned char c = (unsigned char)*text;

        if(c == '"' || c == '\\')
        {
            out[used++] = '\\';
            out[used++] = (char)c;
        }
        else if(c < 0x20)
        {
            used += snprintf(out + used, size - used, "\\u%04x", c);
        }
        else
        {
            out[used++] = (char)c;
        }
    }

    out[used] = '\0';
}

/* ---- now: what the instrument shows, for the page's status view ---------- */

/* A number, or null when it is not known. */
static int json_number(char *out, size_t size, float value, int decimals, bool known)
{
    if(!known || !isfinite(value))
        return snprintf(out, size, "null");

    return snprintf(out, size, "%.*f", decimals, value);
}

static const char *attitude_state(AttitudeStatus status)
{
    switch(status)
    {
    case AttitudeStatus::Fused:       return "fused";
    case AttitudeStatus::GyroOnly:    return "gyro";
    case AttitudeStatus::Calibrating: return "cal";
    default:                          return "none";
    }
}

static esp_err_t handle_now(httpd_req_t *req)
{
    const NavigationSample nav = navigation_sample();
    const AirDataSample air = airspeed_sample();
    const app_settings_t settings = app_settings();
    const int64_t now_us = esp_timer_get_time();

    can_data_t *can = (can_data_t *)malloc(sizeof(can_data_t));

    if(can == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    can_bus_get(can);

    const can_gps_t &gps = can->gps;
    const bool gps_fresh = can_fresh(&gps.velocity_stamp, now_us, CAN_PERIOD_GPS_MS);
    const bool sats_fresh = can_fresh(&gps.quality_stamp, now_us, CAN_PERIOD_GPS_SLOW_MS);
    const bool engine_fresh = can_fresh(&can->engine[0].fast_stamp, now_us,
                                        CAN_PERIOD_ENGINE_FAST_MS);
    const float rpm = can->engine[0].rpm;
    const float gs = gps.ground_speed_ms, track = gps.track_deg;
    const uint8_t fix = gps.fix_type, sats = gps.satellites;

    free(can);

    char v[10][24];
    const AttitudeSample &a = nav.attitude;
    const bool attitude = a.status != AttitudeStatus::NoData;

    json_number(v[0], sizeof(v[0]), a.roll_deg, 1, attitude);
    json_number(v[1], sizeof(v[1]), a.pitch_deg, 1, attitude);
    json_number(v[2], sizeof(v[2]), a.heading_deg, 0, attitude && a.heading_valid);
    json_number(v[3], sizeof(v[3]), nav.vertical.altitude_m, 1, nav.vertical.valid);
    json_number(v[4], sizeof(v[4]), nav.vertical.vertical_speed_ms, 2, nav.vertical.valid);
    json_number(v[5], sizeof(v[5]), air.indicated_ms, 2, air.valid);
    json_number(v[6], sizeof(v[6]), air.true_ms, 2, air.valid);
    json_number(v[7], sizeof(v[7]), gs, 2, gps_fresh);
    json_number(v[8], sizeof(v[8]), track, 0, gps_fresh);
    json_number(v[9], sizeof(v[9]), rpm, 0, engine_fresh);

    char sats_text[8];
    if(sats_fresh && sats != 0xFF)
        snprintf(sats_text, sizeof(sats_text), "%u", sats);
    else
        snprintf(sats_text, sizeof(sats_text), "null");

    char json[640];
    snprintf(json, sizeof(json),
             "{\"units\":\"%s\",\"qnh_hpa\":%.1f,"
             "\"attitude\":\"%s\",\"roll\":%s,\"pitch\":%s,\"hdg\":%s,"
             "\"alt_m\":%s,\"vs_ms\":%s,"
             "\"ias_ms\":%s,\"tas_ms\":%s,\"air_fault\":%s,"
             "\"gps_fix\":%s,\"sats\":%s,\"gs_ms\":%s,\"trk\":%s,"
             "\"rpm\":%s}",
             settings.units == UNITS_AVIATION ? "aviation" : "metric",
             settings.qnh_pa / 100.0f, attitude_state(a.status),
             v[0], v[1], v[2], v[3], v[4], v[5], v[6],
             airspeed_sensor_fault() ? "true" : "false",
             gps_fresh ? (fix == 0 ? "0" : fix == 2 ? "2" : fix == 3 ? "3" :
                          fix == 4 ? "4" : fix == 5 ? "5" : "0") : "null",
             sats_text, v[7], v[8], v[9]);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t handle_status(httpd_req_t *req)
{
    const esp_app_desc_t *app = esp_app_get_description();

    web_server_status_t status;
    web_server_get_status(&status);

    char network[96];

    if(status.joined)
        snprintf(network, sizeof(network), "%s %s", status.ssid, status.ip);
    else
        snprintf(network, sizeof(network), "access point %s",
                 status.ap_ssid);

    int rssi = 0;
    wifi_ap_record_t ap;

    if(status.joined && esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
        rssi = ap.rssi;

    char reset[200];
    json_escape(crash_report_text(), reset, sizeof(reset));

    char escaped_network[200];
    json_escape(network, escaped_network, sizeof(escaped_network));

    char json[640];

    snprintf(json, sizeof(json),
             "{\"version\":\"%s\",\"built\":\"%s %s\",\"partition\":\"%s\","
             "\"uptime_s\":%lld,\"heap_internal\":%u,\"heap_psram\":%u,"
             "\"network\":\"%s\",\"rssi\":%d,\"reset\":\"%s\","
             "\"fb_guard_hits\":%lu}",
             app->version, app->date, app->time,
             esp_ota_get_running_partition()->label,
             (long long)(esp_timer_get_time() / 1000000),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             escaped_network, rssi, reset,
             (unsigned long)diagnostics_guard_hits());

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

/* ---- log ------------------------------------------------------------------ */

/*
 * GET /log?from=N and /stream?from=N: what was written from position N
 * on, up to TRANSFER_BYTES of it, with the position to ask for next in
 * X-Log-Next. from=end returns nothing but that position, for a reader
 * that wants only what comes from now on.
 */
static esp_err_t send_ring(httpd_req_t *req,
                           size_t (*read)(uint32_t *, char *, size_t),
                           uint32_t (*end)(void))
{
    uint32_t position = 0;
    char query[32];
    char value[16];

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
       httpd_query_key_value(query, "from", value, sizeof(value)) == ESP_OK)
        position = (strcmp(value, "end") == 0)
                       ? end() : (uint32_t)strtoul(value, NULL, 10);

    char *buffer = (char *)heap_caps_malloc(TRANSFER_BYTES, MALLOC_CAP_SPIRAM);

    if(buffer == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    const size_t length = read(&position, buffer, TRANSFER_BYTES);

    char next[12];
    snprintf(next, sizeof(next), "%lu", (unsigned long)position);

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "X-Log-Next", next);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const esp_err_t err = httpd_resp_send(req, buffer, (ssize_t)length);

    free(buffer);

    return err;
}

static esp_err_t handle_log(httpd_req_t *req)
{
    return send_ring(req, web_log_read, web_log_end);
}

/* The $DIAG/$COMP sentences, while the diagnostics or compass screen is
 * showing - for tools/sensor_plot.py --url. */
static esp_err_t handle_stream(httpd_req_t *req)
{
    return send_ring(req, web_stream_read, web_stream_end);
}

/* The $TEL/$SYS sentences, always (diagnostics.h) - the page's charts. */
static esp_err_t handle_telemetry(httpd_req_t *req)
{
    return send_ring(req, web_telemetry_read, web_telemetry_end);
}

/* ---- screenshot and screen ------------------------------------------------- */

/*
 * GET /screenshot.bmp: the picture on the panel now, as a 16 bit BMP -
 * the framebuffer's own RGB565, nothing converted, bottom row first as
 * BMP has it.
 *
 * Copied whole first, in a few milliseconds, then sent: sending takes a
 * good fraction of a second, and LVGL swaps buffers every 40 ms and
 * starts repainting the one it gets back, so read out while sending,
 * the picture came out striped with half drawn frames.
 */
static esp_err_t handle_screenshot(httpd_req_t *req)
{
    const uint16_t *shown = (const uint16_t *)lvgl_port_shown_frame();

    if(shown == NULL)
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND,
                                   "no frame drawn yet");

    const uint32_t width = BOARD_LCD_WIDTH;
    const uint32_t height = BOARD_LCD_HEIGHT;
    const uint32_t row_bytes = width * 2;          /* a multiple of 4 */
    const uint32_t pixel_bytes = row_bytes * height;

    uint16_t *frame = (uint16_t *)heap_caps_malloc(pixel_bytes,
                                                   MALLOC_CAP_SPIRAM);

    if(frame == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    memcpy(frame, (const void *)lvgl_port_shown_frame(), pixel_bytes);
    const uint32_t header_bytes = 14 + 40 + 12;

    uint8_t header[14 + 40 + 12] = {};

    auto put32 = [&](int at, uint32_t value) {
        for(int i = 0; i < 4; i++)
            header[at + i] = (uint8_t)(value >> (8 * i));
    };

    header[0] = 'B';
    header[1] = 'M';
    put32(2, header_bytes + pixel_bytes);
    put32(10, header_bytes);
    put32(14, 40);                  /* BITMAPINFOHEADER */
    put32(18, width);
    put32(22, height);              /* positive: bottom row first */
    header[26] = 1;                 /* planes */
    header[28] = 16;                /* bits per pixel */
    put32(30, 3);                   /* BI_BITFIELDS */
    put32(34, pixel_bytes);
    put32(54, 0xF800);              /* red, green, blue masks: RGB565 */
    put32(58, 0x07E0);
    put32(62, 0x001F);

    httpd_resp_set_type(req, "image/bmp");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t err = httpd_resp_send_chunk(req, (const char *)header,
                                          sizeof(header));

    static const uint32_t ROWS_PER_CHUNK = 4;
    uint8_t *buffer =
        (uint8_t *)heap_caps_malloc(row_bytes * ROWS_PER_CHUNK,
                                    MALLOC_CAP_SPIRAM);

    if(buffer == NULL)
        err = ESP_ERR_NO_MEM;

    for(uint32_t done = 0; err == ESP_OK && done < height;
        done += ROWS_PER_CHUNK)
    {
        for(uint32_t r = 0; r < ROWS_PER_CHUNK; r++)
            memcpy(buffer + r * row_bytes,
                   frame + (height - 1 - (done + r)) * width, row_bytes);

        err = httpd_resp_send_chunk(req, (const char *)buffer,
                                    row_bytes * ROWS_PER_CHUNK);
    }

    free(buffer);
    free(frame);

    if(err == ESP_OK)
        err = httpd_resp_send_chunk(req, NULL, 0);

    return err;
}

/* GET /screen?id=N[&menu=1]: show screen N (screen_manager.h's order),
 * and with menu=1 its swipe-down menu. */
static esp_err_t handle_screen(httpd_req_t *req)
{
    char query[32];
    char value[8];

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
       httpd_query_key_value(query, "id", value, sizeof(value)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "screen?id=N, from 0");

    const int id = atoi(value);

    if(id < 0 || id >= SCREEN_COUNT)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "no such screen");

    char menu[4];
    const bool open_menu =
        httpd_query_key_value(query, "menu", menu, sizeof(menu)) == ESP_OK &&
        atoi(menu) == 1;

    screen_manager_request((screen_id_t)id, open_menu);

    return httpd_resp_sendstr(req, "ok");
}

/*
 * GET /touch?x=X&y=Y[&x2=X&y2=Y][&ms=N]: a touch as if on the panel,
 * for testing the screens from here - a tap at (x, y), or with x2, y2 a
 * swipe to there. ms is how long the finger is down: 100 by default, a
 * tap; 300 suits a swipe.
 */
static esp_err_t handle_touch(httpd_req_t *req)
{
    char query[64];
    char value[8];

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "touch?x=X&y=Y[&x2=X&y2=Y][&ms=N]");

    int numbers[5] = { -1, -1, -1, -1, 100 };
    static const char *const KEYS[5] = { "x", "y", "x2", "y2", "ms" };

    for(int i = 0; i < 5; i++)
        if(httpd_query_key_value(query, KEYS[i], value, sizeof(value)) == ESP_OK)
            numbers[i] = atoi(value);

    if(numbers[0] < 0 || numbers[1] < 0 || numbers[4] <= 0 ||
       numbers[4] > 5000)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "touch?x=X&y=Y[&x2=X&y2=Y][&ms=N]");

    /* No end: a tap, where it began. */
    if(numbers[2] < 0 || numbers[3] < 0)
    {
        numbers[2] = numbers[0];
        numbers[3] = numbers[1];
    }

    lvgl_port_inject_touch(numbers[0], numbers[1], numbers[2], numbers[3],
                           (uint32_t)numbers[4]);

    return httpd_resp_sendstr(req, "ok");
}

/* ---- compass calibration ---------------------------------------------------- */

/*
 * GET /compass: the compass swing, for the page to draw - whether one
 * is in progress, how far it has got, every point kept in the
 * horizontal plane and the ellipse fitted to them - and the calibration
 * saved now. JSON.
 */
static esp_err_t handle_compass(httpd_req_t *req)
{
    MagCalibrator::Snapshot *snap = (MagCalibrator::Snapshot *)
        heap_caps_malloc(sizeof(MagCalibrator::Snapshot), MALLOC_CAP_SPIRAM);

    static const size_t JSON_BYTES = 32 * 1024;
    char *json = (char *)heap_caps_malloc(JSON_BYTES, MALLOC_CAP_SPIRAM);

    if(snap == NULL || json == NULL)
    {
        free(snap);
        free(json);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }

    const bool calibrating = magnetometer_calibration_snapshot(snap);
    const MagCalibration saved = magnetometer_calibration();
    const MagCalibratorConfig limits;

    size_t n = 0;

    auto add = [&](const char *format, auto... values) {
        if(n < JSON_BYTES)
            n += snprintf(json + n, JSON_BYTES - n, format, values...);
    };

    add("{\"present\":%s,\"calibrating\":%s,",
        mag_present() ? "true" : "false", calibrating ? "true" : "false");

    add("\"saved\":{\"valid\":%s,\"offset\":[%.2f,%.2f,%.2f],"
        "\"scale\":[%.4f,%.4f,%.4f],\"field\":%.2f},",
        saved.valid ? "true" : "false",
        saved.offset.x, saved.offset.y, saved.offset.z,
        saved.scale.x, saved.scale.y, saved.scale.z, saved.field);

    add("\"limits\":{\"coverage\":%.3f,\"tilt\":%.1f,\"fit_error\":%.3f,"
        "\"samples\":%u,\"dip\":%d}",
        limits.min_coverage_deg / 360.0f, limits.max_tilt_spread_deg,
        limits.max_fit_error, (unsigned)limits.min_samples,
        (int)CONFIG_MAG_DIP_DEG);

    if(calibrating)
    {
        const MagCalibrator::Progress &p = snap->progress;

        add(",\"progress\":{\"samples\":%u,\"coverage\":%.3f,\"tilt\":%.2f,"
            "\"radius\":%.2f,\"fit_error\":%.4f,\"ready\":%s}",
            (unsigned)p.samples, p.coverage, p.tilt_spread_deg, p.radius,
            p.fit_error, p.ready ? "true" : "false");

        if(snap->fitted)
            add(",\"fit\":{\"cu\":%.3f,\"cv\":%.3f,\"au\":%.3f,\"av\":%.3f}",
                snap->centre_u, snap->centre_v, snap->axis_u, snap->axis_v);

        add(",\"points\":[");

        for(int i = 0; i < snap->count; i++)
            add("%s[%.2f,%.2f]", i ? "," : "", snap->u[i], snap->v[i]);

        add("]");
    }

    add("}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const esp_err_t err = (n < JSON_BYTES)
        ? httpd_resp_send(req, json, (ssize_t)n)
        : httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                              "too long");

    free(snap);
    free(json);

    return err;
}

/* ---- CAN bus -------------------------------------------------------------- */

static const char *can_state_name(can_bus_state_t state)
{
    switch(state)
    {
    case CAN_BUS_RUNNING:       return "running";
    case CAN_BUS_ERROR_PASSIVE: return "error passive";
    case CAN_BUS_BUS_OFF:       return "bus off, recovering";
    default:                    return "not started";
    }
}

/*
 * GET /can: everything received from the CAN bus - the bus's own
 * counters, then every message of the protocol with how long ago it
 * last came, whether that is still within its timeout, and its values
 * (null where the sender marked one not available), then the nodes
 * heard from. JSON.
 */
static esp_err_t handle_can(httpd_req_t *req)
{
    can_data_t *data = (can_data_t *)
        heap_caps_malloc(sizeof(can_data_t), MALLOC_CAP_SPIRAM);

    static const size_t JSON_BYTES = 12 * 1024;
    char *json = (char *)heap_caps_malloc(JSON_BYTES, MALLOC_CAP_SPIRAM);

    if(data == NULL || json == NULL)
    {
        free(data);
        free(json);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }

    can_bus_get(data);
    const int64_t now_us = esp_timer_get_time();

    size_t n = 0;

    auto add = [&](const char *format, auto... values) {
        if(n < JSON_BYTES)
            n += snprintf(json + n, JSON_BYTES - n, format, values...);
    };

    /* A value, or null for "not available" - JSON has no NaN. */
    auto value = [&](const char *key, double v, int decimals) {
        if(isfinite(v))
            add("\"%s\":%.*f,", key, decimals, v);
        else
            add("\"%s\":null,", key);
    };

    /* The comma the last value left, before a closing bracket. */
    auto close = [&](const char *bracket) {
        if(n > 0 && n < JSON_BYTES && json[n - 1] == ',')
            n--;
        add("%s", bracket);
    };

    auto message = [&](unsigned id, const char *name, const char *from,
                       const can_stamp_t &stamp, uint32_t period_ms) {
        add("{\"id\":%u,\"name\":\"%s\",\"from\":\"%s\",\"period_ms\":%lu,"
            "\"count\":%lu,",
            id, name, from, (unsigned long)period_ms,
            (unsigned long)stamp.count);

        if(stamp.count > 0)
            add("\"age_ms\":%lld,",
                (long long)((now_us - stamp.rx_us) / 1000));
        else
            add("\"age_ms\":null,");

        add("\"fresh\":%s,\"v\":{",
            can_fresh(&stamp, now_us, period_ms) ? "true" : "false");
    };

    const can_bus_stats_t &bus = data->bus;

    add("{\"bus\":{\"state\":\"%s\",\"bitrate\":%d,\"tx_pin\":%d,"
        "\"rx_pin\":%d,\"frames\":%lu,\"frames_per_s\":%lu,"
        "\"unknown\":%lu,\"bad_length\":%lu,\"bus_errors\":%lu,"
        "\"rx_lost\":%lu,\"bus_off\":%lu,\"tec\":%lu,\"rec\":%lu,"
        "\"rx_level\":%d},",
        can_state_name(bus.state), BOARD_CAN_BITRATE, BOARD_CAN_TX_PIN,
        BOARD_CAN_RX_PIN, (unsigned long)bus.frames,
        (unsigned long)bus.frames_per_s, (unsigned long)bus.unknown_frames,
        (unsigned long)bus.bad_length, (unsigned long)bus.bus_errors,
        (unsigned long)bus.rx_lost, (unsigned long)bus.bus_off_count,
        (unsigned long)bus.tx_error_counter,
        (unsigned long)bus.rx_error_counter, bus.rx_level);

    add("\"msgs\":[");

    const can_air_data_t &air = data->air;
    message(0x100, "DIFF_PRESSURE", "air data", air.stamp, CAN_PERIOD_AIR_MS);
    value("diff_pa", air.diff_pa, 2);
    value("sensor_c", air.sensor_temp_c, 2);
    add("\"status\":%u,\"sequence\":%u,\"lost\":%lu",
        air.status, air.sequence, (unsigned long)air.sequence_gaps);
    close("}},");

    const can_oat_t &oat = data->oat;
    message(0x101, "OAT", "air data", oat.stamp, CAN_PERIOD_OAT_MS);
    value("oat_c", oat.oat_c, 2);
    value("humidity_pct", oat.humidity_pct, 2);
    close("}},");

    const can_gps_t &gps = data->gps;
    message(0x200, "GPS_POSITION", "GPS", gps.position_stamp,
            CAN_PERIOD_GPS_MS);
    value("lat_deg", gps.latitude_deg, 7);
    value("lon_deg", gps.longitude_deg, 7);
    close("}},");

    message(0x201, "GPS_VELOCITY", "GPS", gps.velocity_stamp,
            CAN_PERIOD_GPS_MS);
    value("gs_ms", gps.ground_speed_ms, 2);
    value("track_deg", gps.track_deg, 2);
    value("vs_ms", gps.vertical_speed_ms, 2);
    add("\"fix\":%u,\"fix_type\":%u", gps.velocity_fix_sequence,
        gps.fix_type);
    close("}},");

    message(0x202, "GPS_ALTITUDE", "GPS", gps.altitude_stamp,
            CAN_PERIOD_GPS_MS);
    value("alt_msl_m", gps.altitude_msl_m, 3);
    value("geoid_m", gps.geoid_separation_m, 1);
    add("\"fix\":%u", gps.altitude_fix_sequence);
    close("}},");

    message(0x203, "GPS_QUALITY", "GPS", gps.quality_stamp,
            CAN_PERIOD_GPS_SLOW_MS);
    value("sats", gps.satellites == 0xFF ? NAN : gps.satellites, 0);
    value("hdop", gps.hdop, 1);
    value("hacc_m", gps.horizontal_accuracy_m, 2);
    value("vacc_m", gps.vertical_accuracy_m, 2);
    value("sacc_ms", gps.speed_accuracy_ms, 2);
    close("}},");

    message(0x204, "GPS_TIME", "GPS", gps.time_stamp, CAN_PERIOD_GPS_SLOW_MS);
    add("\"utc_s\":%lu,\"ms\":%u,\"flags\":%u",
        (unsigned long)gps.utc_s, gps.utc_ms, gps.time_flags);
    close("}},");

    for(int e = 0; e < CAN_ENGINES; e++)
    {
        const can_engine_t &engine = data->engine[e];
        const unsigned base = 0x300 + 0x20 * e;
        const char *from = (e == 0) ? "engine 1" : "engine 2";

        /* Engine 2 only once it has been heard from. */
        if(e > 0 && engine.fast_stamp.count == 0 &&
           engine.slow_stamp.count == 0)
            continue;

        message(base + 0, "ENGINE_FAST", from, engine.fast_stamp,
                CAN_PERIOD_ENGINE_FAST_MS);
        value("rpm", engine.rpm, 0);
        value("map_kpa", engine.manifold_kpa, 2);
        value("oil_kpa", engine.oil_pressure_kpa, 1);
        value("fuel_kpa", engine.fuel_pressure_kpa, 1);
        close("}},");

        message(base + 1, "ENGINE_SLOW", from, engine.slow_stamp,
                CAN_PERIOD_ENGINE_SLOW_MS);
        value("oil_c", engine.oil_temp_c, 1);
        value("coolant_c", engine.coolant_temp_c, 1);
        value("flow_lph", engine.fuel_flow_lph, 2);
        value("volts", engine.bus_volts, 2);
        close("}},");

        message(base + 2, "EGT_1_4", from, engine.egt_stamp,
                CAN_PERIOD_ENGINE_SLOW_MS);
        for(int i = 0; i < 4; i++)
        {
            char key[8];
            snprintf(key, sizeof(key), "egt%d_c", i + 1);
            value(key, engine.egt_c[i], 1);
        }
        close("}},");

        message(base + 3, "CHT_1_4", from, engine.cht_stamp,
                CAN_PERIOD_ENGINE_SLOW_MS);
        for(int i = 0; i < 4; i++)
        {
            char key[8];
            snprintf(key, sizeof(key), "cht%d_c", i + 1);
            value(key, engine.cht_c[i], 1);
        }
        close("}},");

        message(base + 4, "CYL_5_6", from, engine.cyl56_stamp,
                CAN_PERIOD_ENGINE_SLOW_MS);
        value("egt5_c", engine.egt_c[4], 1);
        value("egt6_c", engine.egt_c[5], 1);
        value("cht5_c", engine.cht_c[4], 1);
        value("cht6_c", engine.cht_c[5], 1);
        close("}},");

        message(base + 5, "FUEL_ELECTRICAL", from, engine.fuel_stamp,
                CAN_PERIOD_FUEL_MS);
        value("fuel_left_l", engine.fuel_left_l, 1);
        value("fuel_right_l", engine.fuel_right_l, 1);
        value("amps", engine.battery_amps, 2);
        value("intake_c", engine.intake_temp_c, 1);
        close("}},");

        message(base + 6, "ENGINE_TOTALS", from, engine.totals_stamp,
                CAN_PERIOD_TOTALS_MS);
        value("engine_s", engine.engine_time_s == 0xFFFFFFFFu
                              ? NAN : (double)engine.engine_time_s, 0);
        value("used_l", engine.fuel_used_l, 1);
        value("endurance_min", engine.endurance_min, 0);
        close("}},");
    }

    close("],\"nodes\":[");

    for(int i = 0; i < CAN_NODES; i++)
    {
        const can_node_t &node = data->node[i];

        if(node.stamp.count == 0)
            continue;

        add("{\"node\":%d,\"type\":%u,\"state\":%u,\"fw\":\"%u.%u\","
            "\"uptime_s\":%lu,\"age_ms\":%lld,\"fresh\":%s},",
            i, node.device_type, node.state, node.firmware >> 8,
            node.firmware & 0xFF, (unsigned long)node.uptime_s,
            (long long)((now_us - node.stamp.rx_us) / 1000),
            can_fresh(&node.stamp, now_us, CAN_PERIOD_HEARTBEAT_MS)
                ? "true" : "false");
    }

    close("]}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const esp_err_t err = (n < JSON_BYTES)
        ? httpd_resp_send(req, json, (ssize_t)n)
        : httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                              "too long");

    free(data);
    free(json);

    return err;
}

/* ---- route ------------------------------------------------------------------ */

/* GPX files bigger than this are refused unread. */
static const size_t GPX_MAX_BYTES = 512 * 1024;

/*
 * GET /route: the route and the guidance along it, JSON - "count",
 * "active" (index, -1 none), "direct", the GPS "fix" and "track_deg",
 * "guidance" (null without a fix) and every waypoint with the leg into
 * it from the one before.
 */
static esp_err_t handle_route_get(httpd_req_t *req)
{
    Route *route = (Route *)heap_caps_malloc(sizeof(Route), MALLOC_CAP_SPIRAM);

    static const size_t JSON_BYTES = 24 * 1024;
    char *json = (char *)heap_caps_malloc(JSON_BYTES, MALLOC_CAP_SPIRAM);

    if(route == NULL || json == NULL)
    {
        free(route);
        free(json);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");
    }

    route_status_t status;
    route_store_status(&status);
    route_store_get(route);

    const RouteGuidance &g = status.guidance;
    size_t n = 0;

    auto add = [&](const char *format, auto... values) {
        if(n < JSON_BYTES)
            n += snprintf(json + n, JSON_BYTES - n, format, values...);
    };

    /* A value, or null - JSON has no NaN. */
    auto number = [&](const char *format, float value) {
        if(isfinite(value))
            add(format, (double)value);
        else
            add("null");
    };

    add("{\"count\":%d,\"active\":%d,\"direct\":%s,\"fix\":%s,\"track_deg\":",
        route->count, g.to, g.direct ? "true" : "false",
        status.have_fix ? "true" : "false");
    number("%.1f", status.have_track ? status.track_deg : NAN);
    add(",\"gs_ms\":");
    number("%.1f", status.ground_speed_ms);
    add(",\"alt_m\":");
    number("%.1f", status.altitude_m);
    add(",\"guidance\":");

    if(g.valid)
    {
        add("{\"dist_m\":%.0f,\"brg_deg\":%.1f,\"dtk_deg\":%.1f,"
            "\"xte_m\":%.0f,\"to_go_m\":%.0f,\"vdev_m\":",
            g.distance_m, (double)g.bearing_deg,
            (double)g.desired_track_deg, (double)g.cross_track_m,
            (double)g.along_track_to_go_m);
        number("%.0f", g.vertical_valid ? g.vertical_deviation_m : NAN);
        add("}");
    }
    else
    {
        add("null");
    }

    add(",\"wpts\":[");

    for(int i = 0; i < route->count; i++)
    {
        const RouteWaypoint &w = route->waypoint[i];
        char name[ROUTE_NAME_BYTES * 6];
        json_escape(w.name, name, sizeof(name));

        add("%s{\"name\":\"%s\",\"lat\":%.7f,\"lon\":%.7f,\"ele_m\":",
            i ? "," : "", name, w.lat_deg, w.lon_deg);
        number("%.0f", w.elevation_m);

        if(i > 0)
        {
            const RouteWaypoint &p = route->waypoint[i - 1];

            add(",\"leg_m\":%.0f,\"leg_deg\":%.1f}",
                route_distance_m(p.lat_deg, p.lon_deg, w.lat_deg, w.lon_deg),
                route_bearing_deg(p.lat_deg, p.lon_deg, w.lat_deg, w.lon_deg));
        }
        else
        {
            add(",\"leg_m\":null,\"leg_deg\":null}");
        }
    }

    add("]}");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const esp_err_t err = (n < JSON_BYTES)
        ? httpd_resp_send(req, json, (ssize_t)n)
        : httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                              "too long");

    free(route);
    free(json);

    return err;
}

/* POST /route: the body is a GPX file. It replaces the route. */
static esp_err_t handle_route_post(httpd_req_t *req)
{
    if(req->content_len == 0 || req->content_len > GPX_MAX_BYTES)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "send a GPX file, up to 512 KB");

    char *text = (char *)heap_caps_malloc(req->content_len, MALLOC_CAP_SPIRAM);

    if(text == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    size_t used = 0;

    while(used < req->content_len)
    {
        const int received = httpd_req_recv(req, text + used,
                                            req->content_len - used);

        if(received == HTTPD_SOCK_ERR_TIMEOUT)
            continue;

        if(received <= 0)
        {
            free(text);
            return ESP_FAIL;
        }

        used += (size_t)received;
    }

    char message[160];
    const bool loaded = route_store_load_gpx(text, used, message,
                                             sizeof(message));
    free(text);

    if(!loaded)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, message);

    return httpd_resp_sendstr(req, message);
}

/* DELETE /route: no route. */
static esp_err_t handle_route_delete(httpd_req_t *req)
{
    route_store_clear();
    return httpd_resp_sendstr(req, "route cleared");
}

/* POST /route/direct?wpt=N: straight from here to waypoint N, from 0. */
static esp_err_t handle_route_direct(httpd_req_t *req)
{
    char query[32];
    char value[8];

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
       httpd_query_key_value(query, "wpt", value, sizeof(value)) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "route/direct?wpt=N");

    if(!route_store_direct_to(atoi(value)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "no such waypoint");

    return httpd_resp_sendstr(req, "ok");
}

/* ---- firmware update ------------------------------------------------------ */

/* Enough of the image to read its description. */
static const size_t IMAGE_HEAD_BYTES = sizeof(esp_image_header_t) +
                                       sizeof(esp_image_segment_header_t) +
                                       sizeof(esp_app_desc_t);

/*
 * This firmware's builds: its own name, and the one it had before it
 * was renamed, so that either can replace the other over Wi-Fi.
 */
static bool project_accepted(const char *name, size_t size)
{
    static const char *const FORMER_NAMES[] = { "artificial_horizon" };

    if(strncmp(name, esp_app_get_description()->project_name, size) == 0 ||
       strncmp(name, "miniefis", size) == 0)
        return true;

    for(const char *former : FORMER_NAMES)
        if(strncmp(name, former, size) == 0)
            return true;

    return false;
}

/*
 * Turns away anything that is not a build of this firmware - the
 * bootloader, the partition table, another project - before a byte of
 * flash is erased.
 */
static const char *image_problem(const uint8_t *data, size_t length)
{
    if(length < IMAGE_HEAD_BYTES)
        return "too short to be a firmware image";

    esp_image_header_t header;
    memcpy(&header, data, sizeof(header));

    if(header.magic != ESP_IMAGE_HEADER_MAGIC)
        return "not a firmware image";

    if(header.chip_id != ESP_CHIP_ID_ESP32S3)
        return "built for another chip";

    esp_app_desc_t app;
    memcpy(&app, data + sizeof(esp_image_header_t) +
                     sizeof(esp_image_segment_header_t), sizeof(app));

    if(app.magic_word != ESP_APP_DESC_MAGIC_WORD)
        return "not an application image (bootloader? partition table?)";

    if(!project_accepted(app.project_name, sizeof(app.project_name)))
        return "a different project's firmware";

    return NULL;
}

static esp_err_t update_failed(httpd_req_t *req, const char *why)
{
    ESP_LOGE(TAG, "update failed: %s", why);

    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, why);
}

/*
 * Bytes [*received, until) of the upload, into image. Returns what went
 * wrong, or NULL. Reports progress once the screen is the update's.
 */
static const char *receive_range(httpd_req_t *req, uint8_t *image,
                                 size_t *received, size_t until,
                                 bool show_progress)
{
    int timeouts = 0;

    while(*received < until)
    {
        size_t want = until - *received;

        if(want > TRANSFER_BYTES)
            want = TRANSFER_BYTES;

        const int got = httpd_req_recv(req, (char *)image + *received, want);

        if(got == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5)
            continue;

        if(got <= 0)
            return "connection lost during upload";

        *received += (size_t)got;

        if(show_progress)
            update_screen_progress(UPDATE_SCREEN_RECEIVING,
                                   (uint8_t)((uint64_t)*received * 100 /
                                             req->content_len));
    }

    return NULL;
}

/*
 * Erases and writes the other slot, while the display says so
 * (update_screen.h).
 *
 * The upload goes to PSRAM first and the flash work is done in one go
 * afterwards: a bad or broken upload is turned away before anything is
 * erased, and the writing is not held up by the network. The display
 * is generated from internal RAM meanwhile (update_screen.h), so the
 * flash writes cannot disturb it.
 *
 * A block at a time, through the partition API rather than
 * esp_ota_write(): that erases 4 KB sectors, one command each, which
 * took 27 s for an image against 15 s by 64 KB blocks. Setting the
 * boot partition checks the whole image, hash included, before it is
 * accepted, as esp_ota_end() would.
 */
static const char *write_image(const esp_partition_t *target,
                               const uint8_t *image, size_t length)
{
    for(size_t offset = 0; offset < length; offset += WRITE_BLOCK_BYTES)
    {
        const size_t chunk = (length - offset < WRITE_BLOCK_BYTES)
                                 ? length - offset : WRITE_BLOCK_BYTES;

        if(esp_partition_erase_range(target, offset, WRITE_BLOCK_BYTES)
               != ESP_OK)
            return "flash erase failed";

        if(esp_partition_write(target, offset, image + offset, chunk)
               != ESP_OK)
            return "flash write failed";

        update_screen_progress(UPDATE_SCREEN_WRITING,
                               (uint8_t)((uint64_t)(offset + chunk) * 100 /
                                         length));

        vTaskDelay(pdMS_TO_TICKS(BLOCK_PAUSE_MS));
    }

    const esp_err_t selected = esp_ota_set_boot_partition(target);

    if(selected == ESP_ERR_OTA_VALIDATE_FAILED)
        return "image is corrupt";

    if(selected != ESP_OK)
        return "could not select the new image";

    return NULL;
}

static esp_err_t handle_update(httpd_req_t *req)
{
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);

    if(target == NULL)
        return update_failed(req, "no OTA partition - this unit still "
                             "has the old partition table, flash once over USB");

    if(req->content_len > target->size)
        return update_failed(req, "larger than the OTA partition");

    uint8_t *image =
        (uint8_t *)heap_caps_malloc(req->content_len, MALLOC_CAP_SPIRAM);

    if(image == NULL)
        return update_failed(req, "out of memory");

    ESP_LOGI(TAG, "receiving %u bytes for %s", (unsigned)req->content_len,
             target->label);

    /*
     * The head first, with the instruments still up: a wrong file is
     * turned away without disturbing anything. Only an image that looks
     * right takes the display over - from which the only way back is a
     * restart.
     */
    size_t received = 0;
    const size_t head = (req->content_len < IMAGE_HEAD_BYTES)
                            ? req->content_len : IMAGE_HEAD_BYTES;

    const char *problem = receive_range(req, image, &received, head, false);

    if(problem == NULL)
        problem = image_problem(image, received);

    if(problem != NULL)
    {
        free(image);
        return update_failed(req, problem);
    }

    update_screen_begin();
    update_screen_progress(UPDATE_SCREEN_RECEIVING, 0);

    problem = receive_range(req, image, &received, req->content_len, true);

    if(problem == NULL)
    {
        ESP_LOGI(TAG, "received, writing it");

        const int64_t started_us = esp_timer_get_time();

        problem = write_image(target, image, req->content_len);

        ESP_LOGI(TAG, "flash written in %lld ms",
                 (long long)((esp_timer_get_time() - started_us) / 1000));
    }

    free(image);

    if(problem != NULL)
    {
        /* The running firmware is untouched, but the instruments are
         * gone with LVGL: show why on the page, and start again. */
        update_screen_failed();
        restart_soon(UPDATE_FAILED_RESTART_US);

        return update_failed(req, problem);
    }

    ESP_LOGI(TAG, "update written to %s, restarting", target->label);
    update_screen_progress(UPDATE_SCREEN_RESTARTING, 100);

    httpd_resp_sendstr(req, "Installed - restarting. The page picks up the "
                            "log again once it is back.");
    restart_soon(RESTART_DELAY_US);

    return ESP_OK;
}

/* ---- a node's firmware, over the CAN bus (node_update.h) ----------------- */

/* The `node` query parameter: a node that can be updated, or 0. */
static uint8_t query_node(httpd_req_t *req)
{
    char query[32];
    char value[8];

    if(httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
       httpd_query_key_value(query, "node", value, sizeof(value)) != ESP_OK)
        return 0;

    const int node = atoi(value);

    if(node <= 0 || node >= CAN_NODES || node_update_device_type((uint8_t)node) == 0)
        return 0;

    return (uint8_t)node;
}

static esp_err_t handle_node_update(httpd_req_t *req)
{
    const uint8_t node = query_node(req);

    if(node == 0)
        return update_failed(req, "give ?node= of a node with a bootloader "
                             "(3 for the RSU)");

    if(node_update_busy())
        return update_failed(req, "an update is already running");

    if(req->content_len == 0 || req->content_len > NODE_UPDATE_MAX_BYTES)
        return update_failed(req, "not a node's image: wrong size");

    uint8_t *image = (uint8_t *)heap_caps_malloc(req->content_len,
                                                 MALLOC_CAP_SPIRAM);

    if(image == NULL)
        image = (uint8_t *)malloc(req->content_len);

    if(image == NULL)
        return update_failed(req, "out of memory");

    size_t received = 0;
    const char *problem = receive_range(req, image, &received,
                                        req->content_len, false);

    if(problem != NULL)
    {
        free(image);
        return update_failed(req, problem);
    }

    /* Takes the image over, freeing it whatever happens. */
    problem = node_update_start(node, image, req->content_len);

    if(problem != NULL)
        return update_failed(req, problem);

    httpd_resp_sendstr(req, "started");
    return ESP_OK;
}

static esp_err_t handle_node(httpd_req_t *req)
{
    const uint8_t node = query_node(req);

    if(node == 0)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "give ?node= of a node with a bootloader");

    node_update_status_t update;
    node_update_get_status(&update);

    /* The last update was another node's: nothing to say about this one. */
    if(update.node != node)
    {
        memset(&update, 0, sizeof(update));
        update.phase = node_update::Phase::Idle;
    }

    can_data_t *can = (can_data_t *)malloc(sizeof(can_data_t));

    if(can == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    can_bus_get(can);

    const can_node_t heard = can->node[node];
    free(can);

    const bool fresh = can_fresh(&heard.stamp, esp_timer_get_time(),
                                 CAN_PERIOD_HEARTBEAT_MS);

    char message[2 * sizeof(update.message)];
    json_escape(update.message, message, sizeof(message));

    char unit[96] = "null";

    if(heard.stamp.count > 0)
        snprintf(unit, sizeof(unit),
                 "{\"state\":%u,\"fw\":\"%u.%u\",\"fresh\":%s}",
                 heard.state, heard.firmware >> 8, heard.firmware & 0xFF,
                 fresh ? "true" : "false");

    char json[512];
    snprintf(json, sizeof(json),
             "{\"node\":%u,\"busy\":%s,\"phase\":\"%s\",\"percent\":%u,"
             "\"bytes\":%lu,\"image\":\"%s\",\"message\":\"%s\","
             "\"unit\":%s}",
             node, update.busy ? "true" : "false",
             node_update::phase_name(update.phase), update.percent,
             (unsigned long)update.image_bytes, update.image_version,
             message, unit);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t handle_restart(httpd_req_t *req)
{
    ESP_LOGI(TAG, "restart requested from the web page");

    httpd_resp_sendstr(req, "restarting");
    restart_soon(RESTART_DELAY_US);

    return ESP_OK;
}

/* ---- core dump ------------------------------------------------------------ */

/* For idf.py coredump-info --core <file>, against the matching ELF. */
static esp_err_t handle_coredump(httpd_req_t *req)
{
    size_t address = 0;
    size_t size = 0;

    if(esp_core_dump_image_get(&address, &size) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND,
                                   "no core dump stored");

    char *buffer = (char *)heap_caps_malloc(TRANSFER_BYTES, MALLOC_CAP_SPIRAM);

    if(buffer == NULL)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "out of memory");

    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition",
                       "attachment; filename=\"coredump.elf\"");

    esp_err_t err = ESP_OK;

    for(size_t offset = 0; offset < size && err == ESP_OK;
        offset += TRANSFER_BYTES)
    {
        const size_t length = (size - offset < TRANSFER_BYTES)
                                  ? size - offset : TRANSFER_BYTES;

        err = esp_flash_read(NULL, buffer, address + offset, length);

        if(err == ESP_OK)
            err = httpd_resp_send_chunk(req, buffer, (ssize_t)length);
    }

    free(buffer);

    if(err == ESP_OK)
        err = httpd_resp_send_chunk(req, NULL, 0);

    return err;
}

/* ---- network to join ------------------------------------------------------ */

static int hex_digit(char c)
{
    if(c >= '0' && c <= '9') return c - '0';
    if(c >= 'a' && c <= 'f') return c - 'a' + 10;
    if(c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* One field of an application/x-www-form-urlencoded body, decoded. */
static bool form_value(const char *body, const char *key, char *out,
                       size_t size)
{
    const size_t key_length = strlen(key);
    const char *p = body;

    while(p != NULL && *p != '\0')
    {
        if(strncmp(p, key, key_length) == 0 && p[key_length] == '=')
        {
            p += key_length + 1;
            size_t used = 0;

            while(*p != '\0' && *p != '&' && used + 1 < size)
            {
                if(*p == '+')
                {
                    out[used++] = ' ';
                    p++;
                }
                else if(*p == '%' && hex_digit(p[1]) >= 0 &&
                        hex_digit(p[2]) >= 0)
                {
                    out[used++] = (char)(hex_digit(p[1]) * 16 +
                                         hex_digit(p[2]));
                    p += 3;
                }
                else
                {
                    out[used++] = *p++;
                }
            }

            out[used] = '\0';
            return true;
        }

        p = strchr(p, '&');

        if(p != NULL)
            p++;
    }

    return false;
}

static esp_err_t handle_wifi(httpd_req_t *req)
{
    char body[256];

    if(req->content_len >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too long");

    size_t used = 0;

    while(used < req->content_len)
    {
        const int received = httpd_req_recv(req, body + used,
                                            req->content_len - used);

        if(received <= 0)
            return ESP_FAIL;

        used += (size_t)received;
    }

    body[used] = '\0';

    char ssid[33];
    char password[65];

    if(!form_value(body, "ssid", ssid, sizeof(ssid)) || ssid[0] == '\0' ||
       !form_value(body, "password", password, sizeof(password)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "network name missing");

    if(save_credentials(ssid, password) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                   "could not save");

    ESP_LOGI(TAG, "network set to \"%s\" from the web page", ssid);

    s_new_credentials = true;
    xTaskNotifyGive(s_task);

    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req,
        "Saved - joining it now. The unit's address on that network is "
        "shown on its settings screen. <a href=\"/\">back</a>");
}

/* ---- server --------------------------------------------------------------- */

static void start_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();

    config.stack_size = SERVER_STACK_BYTES;
    config.task_priority = TASK_PRIORITY;
    config.lru_purge_enable = true;
    config.max_uri_handlers = 24;       /* the default 8 is all taken */

    if(httpd_start(&s_server, &config) != ESP_OK)
    {
        ESP_LOGE(TAG, "could not start the web server");
        s_server = NULL;
        return;
    }

    static const httpd_uri_t handlers[] = {
        { "/",         HTTP_GET,  handle_page,     NULL },
        { "/status",   HTTP_GET,  handle_status,   NULL },
        { "/now",      HTTP_GET,  handle_now,      NULL },
        { "/log",      HTTP_GET,  handle_log,      NULL },
        { "/stream",   HTTP_GET,  handle_stream,   NULL },
        { "/telemetry", HTTP_GET, handle_telemetry, NULL },
        { "/compass",  HTTP_GET,  handle_compass,  NULL },
        { "/can",      HTTP_GET,  handle_can,      NULL },
        { "/route",    HTTP_GET,  handle_route_get, NULL },
        { "/route",    HTTP_POST, handle_route_post, NULL },
        { "/route",    HTTP_DELETE, handle_route_delete, NULL },
        { "/route/direct", HTTP_POST, handle_route_direct, NULL },
        { "/screenshot.bmp", HTTP_GET, handle_screenshot, NULL },
        { "/screen",   HTTP_GET,  handle_screen,   NULL },
        { "/touch",    HTTP_GET,  handle_touch,    NULL },
        { "/coredump", HTTP_GET,  handle_coredump, NULL },
        { "/update",   HTTP_POST, handle_update,   NULL },
        { "/node",     HTTP_GET,  handle_node,     NULL },
        { "/node/update", HTTP_POST, handle_node_update, NULL },
        { "/restart",  HTTP_POST, handle_restart,  NULL },
        { "/wifi",     HTTP_POST, handle_wifi,     NULL },
    };

    for(const httpd_uri_t &handler : handlers)
        httpd_register_uri_handler(s_server, &handler);

    /* Up and reachable again: a new image has proved itself. */
    confirm_running_image();
}

/* ---- Wi-Fi ---------------------------------------------------------------- */

static void on_event(void *argument, esp_event_base_t base, int32_t id,
                     void *data)
{
    (void)argument;

    if(base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
    {
        s_sta_started = true;
    }
    else if(base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP)
    {
        s_sta_started = false;
        s_attempting = false;
    }
    else if(base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED)
    {
        s_attempting = false;

        status_update([](web_server_status_t *status) {
            status->joined = false;
            status->ip[0] = '\0';
        });
    }
    else if(base == IP_EVENT && id == IP_EVENT_STA_GOT_IP)
    {
        static char ip[16];
        const ip_event_got_ip_t *event = (const ip_event_got_ip_t *)data;

        snprintf(ip, sizeof(ip), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "joined, web page at http://%s", ip);

        status_update([](web_server_status_t *status) {
            status->joined = true;
            status->joining = false;
            strlcpy(status->ip, ip, sizeof(status->ip));
        });
    }
    else
    {
        return;
    }

    xTaskNotifyGive(s_task);
}

static bool initialise(void)
{
    esp_err_t err = esp_netif_init();

    if(err == ESP_OK)
    {
        err = esp_event_loop_create_default();

        if(err == ESP_ERR_INVALID_STATE)    /* someone else made it */
            err = ESP_OK;
    }

    if(err == ESP_OK)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        esp_netif_create_default_wifi_ap();

        const wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
        err = esp_wifi_init(&config);
    }

    if(err != ESP_OK)
    {
        ESP_LOGE(TAG, "Wi-Fi did not start: %s", esp_err_to_name(err));
        return false;
    }

    /* The configuration is set afresh every time; keeping the driver's
     * own copy in NVS would only write flash. */
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_netif_set_hostname(s_sta_netif, "miniefis");

    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);

    return true;
}

static void configure_station(void)
{
    wifi_config_t config;
    memset(&config, 0, sizeof(config));

    strlcpy((char *)config.sta.ssid, s_ssid, sizeof(config.sta.ssid));
    strlcpy((char *)config.sta.password, s_password,
            sizeof(config.sta.password));
    config.sta.threshold.authmode =
        (s_password[0] != '\0') ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    esp_wifi_set_config(WIFI_IF_STA, &config);

    status_update([](web_server_status_t *status) {
        strlcpy(status->ssid, s_ssid, sizeof(status->ssid));
        status->joining = (s_ssid[0] != '\0');
        status->joined = false;
        status->ip[0] = '\0';
    });

    s_join_started_us = esp_timer_get_time();
    s_last_attempt_us = 0;
}

/* Our own network, alongside the attempts to join the configured one. */
static void open_access_point(void)
{
    static char ap_ssid[33];
    static bool ap_open;

    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_AP, mac);
    snprintf(ap_ssid, sizeof(ap_ssid), "MiniEFIS-%02X%02X", mac[4], mac[5]);

    const char *password = CONFIG_WIFI_DEBUG_AP_PASSWORD;
    ap_open = strlen(password) < 8;

    wifi_config_t config;
    memset(&config, 0, sizeof(config));

    strlcpy((char *)config.ap.ssid, ap_ssid, sizeof(config.ap.ssid));
    config.ap.ssid_len = (uint8_t)strlen(ap_ssid);
    config.ap.max_connection = 2;
    config.ap.authmode = ap_open ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    if(!ap_open)
        strlcpy((char *)config.ap.password, password,
                sizeof(config.ap.password));

    /* A change of mode, so a clean restart of the driver. */
    esp_wifi_stop();
    esp_wifi_set_mode(s_ssid[0] != '\0' ? WIFI_MODE_APSTA : WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &config);

    if(s_ssid[0] != '\0')
        configure_station();

    esp_wifi_start();

    s_fallback = true;

    ESP_LOGI(TAG, "access point \"%s\"%s, web page at http://192.168.4.1",
             ap_ssid, ap_open ? " (open)" : "");

    status_update([](web_server_status_t *status) {
        status->access_point = true;
        status->ap_open = ap_open;
        strlcpy(status->ap_ssid, ap_ssid, sizeof(status->ap_ssid));
    });
}

static void start(void)
{
    if(!s_initialised)
    {
        s_initialised = initialise();

        if(!s_initialised)
            return;
    }

    load_credentials();

    s_fallback = false;
    s_running = true;

    if(s_ssid[0] == '\0')
    {
        ESP_LOGI(TAG, "no network set");
        open_access_point();
    }
    else
    {
        ESP_LOGI(TAG, "joining \"%s\"", s_ssid);
        esp_wifi_set_mode(WIFI_MODE_STA);
        configure_station();
        esp_wifi_start();
    }

    start_server();
}

static void stop(void)
{
    s_running = false;

    if(s_server != NULL)
    {
        httpd_stop(s_server);
        s_server = NULL;
    }

    esp_wifi_stop();

    /*
     * Switching off is also how to start over: a network saved from the
     * web page that cannot be joined any more - or was mistyped - would
     * otherwise be tried every time. Only the switch stops it; nothing
     * else does.
     */
    forget_credentials();

    ESP_LOGI(TAG, "off");

    status_update([](web_server_status_t *status) {
        const bool enabled = status->enabled;
        memset(status, 0, sizeof(*status));
        status->enabled = enabled;
    });
}

static bool access_point_in_use(void)
{
    wifi_sta_list_t stations;

    return s_fallback && esp_wifi_ap_get_sta_list(&stations) == ESP_OK &&
           stations.num > 0;
}

/* Keeps trying the network, and opens the access point if it will not
 * have us. */
static void keep_joining(void)
{
    if(s_ssid[0] == '\0')
        return;

    web_server_status_t status;
    web_server_get_status(&status);

    const int64_t now = esp_timer_get_time();

    /* The time allowed to join runs from when the connection is lost,
     * not from start-up. */
    if(status.joined)
        s_join_started_us = now;

    if(status.joined || s_attempting || !s_sta_started)
        return;

    if(!s_fallback && now - s_join_started_us > JOIN_TIMEOUT_US)
    {
        ESP_LOGW(TAG, "could not join \"%s\"", s_ssid);
        open_access_point();
        return;
    }

    /* Someone is on the access point: scanning would cut them off. */
    if(access_point_in_use())
        return;

    const int64_t interval = s_fallback ? FALLBACK_RETRY_US : RETRY_US;

    if(s_last_attempt_us != 0 && now - s_last_attempt_us < interval)
        return;

    s_last_attempt_us = now;

    if(esp_wifi_connect() == ESP_OK)
        s_attempting = true;
}

static void wifi_task(void *argument)
{
    (void)argument;

    while(true)
    {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));

        if(s_wanted && !s_running)
            start();
        else if(!s_wanted && s_running)
            stop();

        if(!s_running)
            continue;

        if(s_new_credentials)
        {
            s_new_credentials = false;
            load_credentials();

            esp_wifi_disconnect();
            s_attempting = false;

            /* From the access point there was no station to set up. */
            if(s_fallback)
                open_access_point();
            else
                configure_station();
        }

        keep_joining();
    }
}

void web_server_set_enabled(bool enabled)
{
    s_wanted = enabled;

    portENTER_CRITICAL(&s_status_lock);
    s_status.enabled = enabled;
    portEXIT_CRITICAL(&s_status_lock);

    if(s_task != NULL)
        xTaskNotifyGive(s_task);
}

void web_server_init(void)
{
    const BaseType_t created = xTaskCreate(wifi_task, "web_server",
                                           TASK_STACK_BYTES, NULL,
                                           TASK_PRIORITY, &s_task);

    if(created != pdPASS)
    {
        ESP_LOGE(TAG, "could not start the task");
        s_task = NULL;
    }

    if(s_task != NULL && app_settings().wifi)
        web_server_set_enabled(true);
    else
        confirm_running_image();    /* got this far: good enough */
}
