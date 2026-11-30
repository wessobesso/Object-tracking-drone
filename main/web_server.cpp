#include "web_server.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <math.h>

#include "esp_cache.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "auto_flight.h"
#include "fc_command_centre.h"
#include "fc_mavlink.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "img_converters.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include "tone_lut.h"

namespace {
constexpr char TAG[] = "WebCam";
constexpr char AP_SSID[] = "GreenLaserCam";
constexpr char AP_PASSWORD[] = "LaserTrack30!";
constexpr size_t LEGACY_HEADER_BYTES = 36;
constexpr size_t GREEN_BOX_BYTES = 2 + CAMERA_MAX_GREEN_BOXES * 8;
constexpr size_t HEADER_BYTES = LEGACY_HEADER_BYTES + GREEN_BOX_BYTES;
// The detector's 200x148 sample is what the browser draws. JPEG keeps
// that resolution on screen without shipping 59 KB of raw pixels per frame.
constexpr size_t STREAM_WIDTH = 200;
constexpr size_t STREAM_HEIGHT = 148;
constexpr size_t PREVIEW_BYTES = STREAM_WIDTH * STREAM_HEIGHT * sizeof(uint16_t);
// 4:2:0 at a high quality setting. Measured frames are a few KB, so the
// radio can keep up, and luma stays at the full 200x148 sample.
constexpr int JPEG_QUALITY = 85;
constexpr size_t MAX_JPEG_BYTES = 48 * 1024;
constexpr size_t MASK_BYTES = (STREAM_WIDTH * STREAM_HEIGHT + 7) / 8;
// Trailer: height_mm (2) + exposure (2) + bright_v (2) + dark_v (2) + hot (2)
// + laser_cands (1) + track_state (1) + track_flags (1) + preview_tone (1)
// + dist_q4 (2) + sat_permille (2) + dark_p20 (1) + pad (1) + bloom (2).
constexpr size_t TRAILER_BYTES = 22;
constexpr size_t PACKET_BYTES = HEADER_BYTES + MAX_JPEG_BYTES + MASK_BYTES * 2 + TRAILER_BYTES;

extern "C" int greenlaser_current_exposure(void);
extern "C" void greenlaser_ae_telemetry(uint8_t *bright_v, uint8_t *dark_v,
                                        uint16_t *hot_permille);
extern "C" void greenlaser_ae_telemetry_ex(uint8_t *bright_v, uint8_t *dark_v,
                                           uint8_t *dark_p20, uint16_t *hot_permille,
                                           uint16_t *sat_permille, uint16_t *bloom,
                                           uint8_t *preview_tone);

// Preview-only tone curve (built once). Detection buffers are never touched.
uint8_t g_preview_tone_lut[256];
bool g_preview_tone_lut_ready = false;

void ensure_preview_tone_lut(void)
{
    if (g_preview_tone_lut_ready) return;
    tone_lut_build(g_preview_tone_lut, (uint8_t)PREVIEW_TONE_KNEE,
                   (uint8_t)PREVIEW_TONE_STRENGTH);
    g_preview_tone_lut_ready = true;
}

SemaphoreHandle_t frame_mutex;
// Per-server frame-ready binaries so :80 and :81 /frame never steal each
// other's wakeups. Binary (not counting) keeps latest-frame semantics.
SemaphoreHandle_t frame_ready_80;
SemaphoreHandle_t frame_ready_81;
uint8_t *packet_bufs[2];
uint8_t *published_packet;
// Per-server TX staging + 4 KB bounce buffer. :80 and :81 /frame handlers
// each own one so concurrent chunked sends cannot clobber each other.
struct FrameTxCtx {
    uint8_t *packet;
    uint8_t scratch[4096];
    SemaphoreHandle_t ready;
};
FrameTxCtx frame_tx_ctx[2];
size_t published_bytes;
int packet_build_idx;
// Double-buffered preview owned by the web server. Detection copies into the
// free slot; JPEG reads the other. Masks are precomputed on core 1.
struct PreviewSlot {
    uint16_t *pixels;
    uint8_t *green_mask;
    uint8_t *laser_mask;
    camera_detection_summary_t summary;
};
PreviewSlot preview_slots[2];
volatile int preview_ready_slot;
TaskHandle_t jpeg_task_handle;
volatile uint32_t encode_busy;
volatile int64_t last_view_us;
bool frame_available;
httpd_handle_t server;
httpd_handle_t video_server;
bool video_server_ok;
volatile uint32_t diag_publish_ok;
volatile uint32_t diag_publish_busy;
volatile uint32_t diag_publish_noview;
volatile uint32_t diag_jpeg_ok;
volatile uint32_t diag_http_ok;

void wifi_event_log(void *, esp_event_base_t base, int32_t id, void *data)
{
    if (base != WIFI_EVENT) return;
    const unsigned free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        const auto *event = static_cast<wifi_event_ap_staconnected_t *>(data);
        ESP_LOGI(TAG, "Client connected: " MACSTR " aid=%d free_internal=%u",
                 MAC2STR(event->mac), event->aid, free_internal);
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto *event = static_cast<wifi_event_ap_stadisconnected_t *>(data);
        ESP_LOGW(TAG, "Client disconnected: " MACSTR " reason=%d free_internal=%u",
                 MAC2STR(event->mac), event->reason, free_internal);
    } else if (id == WIFI_EVENT_AP_START) {
        ESP_LOGI(TAG, "Access point radio started, free_internal=%u", free_internal);
    } else if (id == WIFI_EVENT_AP_STOP) {
        ESP_LOGE(TAG, "Access point radio stopped");
    }
}

const char INDEX_HTML[] = R"HTML(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Camera Feed</title><style>
body{margin:0;background:#111;color:#eee;font:16px system-ui}header{padding:16px 12px 10px;text-align:center}h1{font-size:1.35rem;font-weight:600;margin:0}#stage{display:flex;justify-content:center;align-items:flex-start;gap:14px;padding:4px 16px 0;flex-wrap:wrap}#view{width:min(760px,calc(100vw - 300px));max-width:100%;height:auto;border:1px solid #3c3c3c;background:#000;display:block}#stats{width:240px;flex:0 0 240px;border:1px solid #3c3c3c;background:#1a1a1a;color:#9fd39f;border-radius:6px;padding:10px 12px;font:14px ui-monospace,SFMono-Regular,monospace;text-align:left;line-height:1.6}#masks{display:flex;justify-content:center;align-items:flex-start;gap:28px;padding:18px 16px 12px;flex-wrap:wrap}.mask{display:flex;flex-direction:column;align-items:center;gap:6px}.mask canvas{width:min(36vw,280px);height:auto;border:1px solid #3c3c3c;background:#000;image-rendering:pixelated}.mask div{color:#aaa;font-size:.85rem}
#fc{max-width:980px;margin:0 auto 28px;padding:0 16px}#fc .panel{border:1px solid #3c3c3c;background:#1a1a1a;border-radius:6px;padding:14px 16px}#fc h2{margin:0 0 8px;font-size:1.1rem;font-weight:600}#fc .hint{color:#aaa;font-size:.85rem;margin:0 0 12px;line-height:1.45}#fc .row{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin:0 0 12px}#fc .tracking-panel .row{gap:8px;margin-bottom:8px}#fc .tracking-panel .hint{margin-bottom:8px;line-height:1.4}#fc .pill{display:inline-block;border:1px solid #3c3c3c;border-radius:6px;padding:4px 10px;font:13px ui-monospace,SFMono-Regular,monospace;background:#141414}#fc .ok{color:#9fd39f;border-color:#2f5f2f}#fc .bad{color:#ff8f8f;border-color:#5f2f2f}#fc .warn{color:#e6c07b;border-color:#5f4f2f}#fc .motor{display:grid;grid-template-columns:88px 1fr 64px auto;gap:8px;align-items:center;margin:8px 0}#fc input[type=range]{width:100%}#fc .val{font:14px ui-monospace,SFMono-Regular,monospace;text-align:right}#fc .step{display:flex;gap:4px}#fc button{background:#222;color:#eee;border:1px solid #555;border-radius:6px;padding:8px 12px;font:14px system-ui;cursor:pointer}#fc button:disabled{opacity:.4;cursor:not-allowed}#fc button.danger{background:#3a1515;border-color:#8a3030;color:#ffb0b0}#fc button.go{background:#153a15;border-color:#308a30;color:#b0ffb0}#fc .actions{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}#fc .tracking-panel .actions{margin-top:8px}#fc .panel-disabled{position:relative;pointer-events:none;user-select:none}#fc .panel-disabled-overlay{position:absolute;inset:0;background:rgba(160,16,16,.62);display:flex;align-items:center;justify-content:center;z-index:10;border-radius:6px}#fc .panel-disabled-overlay span{font:700 2.1rem system-ui;color:#fff;letter-spacing:.18em;text-shadow:0 2px 10px rgba(0,0,0,.85)}@media(max-width:720px){#view{width:100%}#stats{width:100%;flex-basis:auto}#fc .motor{grid-template-columns:72px 1fr;grid-template-areas:"label val" "slider slider" "step step"}#fc .motor .label{grid-area:label}#fc .motor input{grid-area:slider}#fc .motor .val{grid-area:val}#fc .motor .step{grid-area:step}}
</style></head><body><header><h1>ESP32 Camera Feed</h1></header>
<div id="stage"><canvas id="view"></canvas><div id="stats"></div></div>
<div id="masks"><div class="mask"><canvas id="greenmask"></canvas><div>Green mask</div></div><div class="mask"><canvas id="lasermask"></canvas><div>Laser mask</div></div></div>
<section id="fc"><div class="panel panel-disabled" id="stabilizePanel" aria-disabled="true">
<div class="panel-disabled-overlay" aria-hidden="true"><span>DISABLED</span></div>
<h2>Stabilized Flight (STABILIZE)</h2>
<p class="hint"><b>RC ≠ motor-test ≠ ESC.</b> STABILIZE holds attitude only — <b>no position hold</b>. Mixing stays on ArduPilot; per-motor test scales apply to <b>Motor Test only</b>. <b>Revoke Flight = one-click FORCE DISARM</b>. Throttle 0.1% steps: 0→1100; 0.1–100%→1131–1900 (full RC3 stick ≠ 100% thrust).</p>
<div class="row">
<span id="flLink" class="pill bad">Link: —</span>
<span id="flMode" class="pill">Mode: —</span>
<span id="flArmed" class="pill">ARM: —</span>
<span id="flFlight" class="pill">Flight: locked</span>
<span id="flThr" class="pill">RC thr: 0%</span>
<span id="flRcPwm" class="pill">RC µs: —</span>
<span id="flMotOut" class="pill">Motors: —</span>
<span id="flEscRpm" class="pill">ESC eRPM: —</span>
<span id="flEscCnt" class="pill">ESC cnt: —</span>
<span id="flAtt" class="pill">R/P/Y: —</span>
<span id="flStatus" class="pill">Status: —</span>
</div>
<div class="motor"><div class="label">Throttle</div><input id="thrSlider" type="range" min="0" max="1000" value="0" disabled><div class="val" id="thrVal">0.0%</div><div class="step"><button type="button" id="thrMinus" disabled>-1</button><button type="button" id="thrPlus" disabled>+1</button></div></div>
<div class="actions">
<button type="button" id="btnFlight" class="go">Authorize Flight</button>
<button type="button" id="btnArm" disabled>ARM</button>
<button type="button" id="btnFlightDisarm" class="danger" disabled>DISARM</button>
<button type="button" id="btnThrZero" class="danger" disabled>Throttle 0%</button>
</div>
</div>
<div class="panel tracking-panel" style="margin-top:14px">
<h2>Indoor Object Tracking (Manual-First, STABILIZE)</h2>
<p class="hint"><b>Manual flight:</b> With Control TX ACTIVE, click <b>Arm for Manual Flight</b> once the aircraft is clear; it enables only with STABILIZE, neutral sticks, and throttle at 5% or less. Arming may spin the motors. Then raise throttle on the Taranis. After flying over the target and waiting for Green and Laser readiness, set <b>A6 to +1</b> to start tracking; set <b>A6 to −1</b> to return control to PILOT. Stick movement also returns control to PILOT.</p>
<div class="row">
<span id="autoState" class="pill">STATE: IDLE</span>
<span id="autoOwner" class="pill">Owner: NONE</span>
<span id="autoMode" class="pill">FC Mode: —</span>
<span id="autoStatus" class="pill">Status: —</span>
</div>
<div class="row">
<span id="autoGreenReady" class="pill bad">Green object detected: NO</span>
<span id="autoLaserReady" class="pill bad">Laser height detected: NO</span>
<span id="autoCmd" class="pill">Cmd: —</span>
</div>
<div class="row">
<button type="button" id="btnGpBridge" class="go" disabled>Connect Controller</button>
<span id="gpStatus" class="pill">Controller: checking…</span>
<span id="gpCalStatus" class="pill warn">Control TX: LOCKED (map &amp; calibrate neutral + low thr)</span>
<span id="gpAxes" class="pill">Assigned RC1-4: —</span>
<span id="gpNeutral" class="pill">Sticks: —</span>
</div>
<p class="hint" id="gpHint" style="margin:0 0 6px">Setup: Connect Controller → map the four flight axes → center Roll/Pitch/Yaw and lower throttle to 5% or less → Confirm Mapping &amp; Neutral. A6 controls tracking (−1 off, +1 on); a tone signals when tracking is ready. <b>Control TX: ACTIVE</b> means inputs are streaming.</p>
<div class="row"><span id="gpRaw" class="pill">Raw axes: —</span></div>
<div id="gpMapBox" class="row" style="gap:6px;font-size:12px">
<span>RC1 Roll:<select id="mapR" disabled><option value="-1">—</option><option value="0">A0</option><option value="1">A1</option><option value="2">A2</option><option value="3">A3</option><option value="4">A4</option><option value="5">A5</option><option value="6">A6</option><option value="7">A7</option></select><label><input type="checkbox" id="invR" disabled>Inv</label><button type="button" id="detR" disabled>Detect</button></span>
<span>RC2 Pitch:<select id="mapP" disabled><option value="-1">—</option><option value="0">A0</option><option value="1">A1</option><option value="2">A2</option><option value="3">A3</option><option value="4">A4</option><option value="5">A5</option><option value="6">A6</option><option value="7">A7</option></select><label><input type="checkbox" id="invP" disabled>Inv</label><button type="button" id="detP" disabled>Detect</button></span>
<span>RC3 Thr:<select id="mapT" disabled><option value="-1">—</option><option value="0">A0</option><option value="1">A1</option><option value="2">A2</option><option value="3">A3</option><option value="4">A4</option><option value="5">A5</option><option value="6">A6</option><option value="7">A7</option></select><label><input type="checkbox" id="invT" disabled>Inv</label><button type="button" id="detT" disabled>Detect</button></span>
<span>RC4 Yaw:<select id="mapY" disabled><option value="-1">—</option><option value="0">A0</option><option value="1">A1</option><option value="2">A2</option><option value="3">A3</option><option value="4">A4</option><option value="5">A5</option><option value="6">A6</option><option value="7">A7</option></select><label><input type="checkbox" id="invY" disabled>Inv</label><button type="button" id="detY" disabled>Detect</button></span>
<button type="button" id="btnGpCal" class="go" disabled>Confirm Mapping &amp; Neutral</button>
<button type="button" id="btnGpReset" disabled>Reset Map</button>
</div>
<div class="row">
<span>Tracking switch (A6):</span>
<span id="gpTrackSwitchStatus" class="pill warn">Waiting for controller</span>
<span id="gpToneStatus" class="pill">Ready tone: waiting for user gesture</span>
</div>
<div class="actions">
<button type="button" id="btnPilotArm" class="go" disabled>Arm for Manual Flight</button>
<span id="pilotArmStatus" class="pill warn">Arm status: waiting for FC state</span>
<button type="button" id="btnAutoStart" class="go" disabled>START OBJECT TRACKING</button>
<button type="button" id="btnAutoLand" disabled>Land Drone</button>
<button type="button" id="btnAutoEstop" class="danger">Emergency Disarm</button>
<button type="button" id="btnAutoClear" disabled>Clear Safety Latch</button>
</div>
</div>
<div class="panel tracking-panel" style="margin-top:14px">
<h2>Target Acquisition &amp; Handover to Tracking (400&nbsp;mm, STABILIZE)</h2>
<p class="hint">Hold/fly the already-armed aircraft in <b>STABILIZE</b> over the green object and laser until both independent readiness indicators are green. <b>Start Acquisition Tracking (400&nbsp;mm)</b> hands control from <b>PILOT</b> to the existing bounded tracking controller (centres green object and regulates laser height to <b>400&nbsp;mm</b>). No GPS/LOITER, auto-arm, or auto-takeoff; any stick movement immediately returns control to <b>PILOT</b>.</p>
<div class="row">
<button type="button" id="btnAcqToggle" class="go">Enable Acquisition</button>
<span id="acqWorkflowState" class="pill">Acquisition: DISABLED</span>
<span id="acqGreenReady" class="pill bad">Green detected: NO</span>
<span id="acqLaserReady" class="pill bad">Laser detected: NO</span>
<span id="acqHeight" class="pill">Live laser height: —</span>
<span id="acqTarget" class="pill">Target height: 400 mm</span>
</div>
<div class="row">
<span id="acqOwner" class="pill">Owner: NONE</span>
<span id="acqState" class="pill">State: IDLE</span>
<span id="acqGate" class="pill warn">Start gate: waiting</span>
</div>
<div class="actions">
<button type="button" id="btnAcqStart" class="go" disabled>Start Acquisition Tracking (400 mm)</button>
<button type="button" id="btnAcqLand" disabled>Land Drone</button>
<button type="button" id="btnAcqEstop" class="danger">Emergency Disarm</button>
<button type="button" id="btnAcqClear" disabled>Clear Safety Latch</button>
</div>
</div>
<div class="panel" style="margin-top:14px">
<h2>Motor Test (props off)</h2>
<p class="hint">ArduPilot DO_MOTOR_TEST (one motor at a time). <b>Props off.</b> Logical cmd → sent PWM via per-motor scale: <code>sent = 1000 + (logical−1000) × scale</code>. Defaults all motors 1.00×. Scales apply to <b>motor test only</b> — not flight mixing. Equal eRPM ≠ equal thrust.</p>
<div class="row">
<span id="fcLink" class="pill bad">Link: —</span>
<span id="fcArmed" class="pill">FC ARM: —</span>
<span id="fcTest" class="pill">Motor test: locked</span>
<span id="fcRpm" class="pill">eRPM: —</span>
<span id="fcStatus" class="pill">Status: —</span>
</div>
<div class="motor"><div class="label">Master</div><input id="mMaster" type="range" min="1000" max="2000" value="1000" disabled><div class="val" id="vMaster">1000</div><div class="step"><button type="button" data-master="-10" disabled>-</button><button type="button" data-master="10" disabled>+</button></div></div>
<div class="motor"><div class="label">Motor 1</div><input id="m1" type="range" min="1000" max="2000" value="1000" disabled><div class="val" id="v1">1000</div><div class="step"><button type="button" data-motor="1" data-delta="-10" disabled>-</button><button type="button" data-motor="1" data-delta="10" disabled>+</button></div></div>
<div class="motor"><div class="label">scale1</div><input id="s1" type="range" min="500" max="1500" value="1000" disabled><div class="val" id="vs1">1.00×</div><div class="step"><button type="button" data-scale="1" data-delta="-25" disabled>-</button><button type="button" data-scale="1" data-delta="25" disabled>+</button></div></div>
<div class="motor"><div class="label">Motor 2</div><input id="m2" type="range" min="1000" max="2000" value="1000" disabled><div class="val" id="v2">1000</div><div class="step"><button type="button" data-motor="2" data-delta="-10" disabled>-</button><button type="button" data-motor="2" data-delta="10" disabled>+</button></div></div>
<div class="motor"><div class="label">scale2</div><input id="s2" type="range" min="500" max="1500" value="1000" disabled><div class="val" id="vs2">1.00×</div><div class="step"><button type="button" data-scale="2" data-delta="-25" disabled>-</button><button type="button" data-scale="2" data-delta="25" disabled>+</button></div></div>
<div class="motor"><div class="label">Motor 3</div><input id="m3" type="range" min="1000" max="2000" value="1000" disabled><div class="val" id="v3">1000</div><div class="step"><button type="button" data-motor="3" data-delta="-10" disabled>-</button><button type="button" data-motor="3" data-delta="10" disabled>+</button></div></div>
<div class="motor"><div class="label">scale3</div><input id="s3" type="range" min="500" max="1500" value="1000" disabled><div class="val" id="vs3">1.00×</div><div class="step"><button type="button" data-scale="3" data-delta="-25" disabled>-</button><button type="button" data-scale="3" data-delta="25" disabled>+</button></div></div>
<div class="motor"><div class="label">Motor 4</div><input id="m4" type="range" min="1000" max="2000" value="1000" disabled><div class="val" id="v4">1000</div><div class="step"><button type="button" data-motor="4" data-delta="-10" disabled>-</button><button type="button" data-motor="4" data-delta="10" disabled>+</button></div></div>
<div class="motor"><div class="label">scale4</div><input id="s4" type="range" min="500" max="1500" value="1000" disabled><div class="val" id="vs4">1.00×</div><div class="step"><button type="button" data-scale="4" data-delta="-25" disabled>-</button><button type="button" data-scale="4" data-delta="25" disabled>+</button></div></div>
<div class="row"><span id="fcSent" class="pill">Sent PWM: —</span><span id="fcScales" class="pill">Test scales: 1.00×/1.00×/1.00×/1.00×</span></div>
<div class="actions">
<button type="button" id="btnEnable" class="go">Authorize Motor Test</button>
<button type="button" id="btnStop" class="danger" disabled>Stop Motors</button>
<button type="button" id="btnDisarm" class="danger">DISARM / Lock</button>
</div>
</div></section>
<script>
const canvas=document.getElementById('view'),ctx=canvas.getContext('2d',{alpha:false}),stats=document.getElementById('stats');
const greenCanvas=document.getElementById('greenmask'),laserCanvas=document.getElementById('lasermask');
const greenCtx=greenCanvas.getContext('2d',{alpha:false}),laserCtx=laserCanvas.getContext('2d',{alpha:false});
let last=performance.now(),shown=0,fpsText='— display FPS',greenImg=null,laserImg=null;
function u16(v,o){return v.getUint16(o,true)}
function dot(x,y,color){ctx.fillStyle=color;ctx.fillRect(x,y,2,2);}
function rect(v,o,color,label,dotColor,cx,cy){const x=u16(v,o),y=u16(v,o+2),w=u16(v,o+4),h=u16(v,o+6);if(!(w&&h))return;ctx.strokeStyle=color;ctx.lineWidth=2;ctx.strokeRect(x+.5,y+.5,w,h);ctx.fillStyle=color;ctx.font='9px monospace';ctx.fillText(label,x+2,Math.max(9,y-2));const dx=(cx==null)?x+((w-1)>>1):cx,dy=(cy==null)?y+((h-1)>>1):cy;dot(dx,dy,dotColor);}
function drawMask(el,ictx,img,bytes,w,h,r,g,b){if(el.width!==w||el.height!==h){el.width=w;el.height=h;img=null;}if(!img)img=ictx.createImageData(w,h);const d=img.data,n=w*h;for(let i=0;i<n;i++){const on=(bytes[i>>3]>>(i&7))&1,o=i*4;d[o]=on?r:0;d[o+1]=on?g:0;d[o+2]=on?b:0;d[o+3]=255;}ictx.putImageData(img,0,0);return img;}
function showStats(lines){stats.replaceChildren(...lines.map(t=>{const d=document.createElement('div');d.textContent=t;return d;}));}
function trackLabel(state,flags){const names=['lost','confirming','tracking','holding','reacquiring'];const n=names[state]||'lost';const bits=[];if(flags&1)bits.push('tentative');if(flags&2)bits.push('confirmed');if(flags&4)bits.push('hold');if(flags&8)bits.push('reacq');return bits.length?n+' ('+bits.join(',')+')':n;}
function centerLines(v,greenCount,flags){const lines=['\u00a0'];if(!greenCount)lines.push('Green: (—, —)');else{for(let i=0;i<greenCount;i++){const o=38+i*8,bw=u16(v,o+4),bh=u16(v,o+6);if(!(bw&&bh))continue;const name=greenCount>1?'Green '+(i+1):'Green';lines.push(name+': ('+(u16(v,o)+((bw-1)>>1))+', '+(u16(v,o+2)+((bh-1)>>1))+')');}}lines.push((flags&2)?'Laser: ('+u16(v,22)+', '+u16(v,24)+')':'Laser: (—, —)');return lines;}
ctx.imageSmoothingEnabled=true;
showStats(['Connecting to ESP32…']);
const VIDEO={port:81,useAlt:false};
function frameUrl(){const h=location.hostname||'192.168.4.1';return VIDEO.useAlt?(location.origin+'/frame?'+Date.now()):('http://'+h+':'+VIDEO.port+'/frame?'+Date.now());}
async function loop(){while(true){try{const r=await fetch(frameUrl(),{cache:'no-store',mode:'cors'});if(!r.ok)throw Error('Waiting for camera');const a=await r.arrayBuffer(),v=new DataView(a);if(a.byteLength<102||String.fromCharCode(...new Uint8Array(a,0,4))!=='GLD1')throw Error('Bad frame');const w=u16(v,4),h=u16(v,6),flags=u16(v,8),jpegLen=u16(v,34),greenCount=u16(v,36);if(jpegLen<2||102+jpegLen>a.byteLength)throw Error('Bad frame');if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}const bmp=await createImageBitmap(new Blob([a.slice(102,102+jpegLen)],{type:'image/jpeg'}));ctx.drawImage(bmp,0,0,w,h);bmp.close();for(let i=0;i<greenCount;i++)rect(v,38+i*8,'#00ff55','GREEN','#ff2bd6');if(flags&2)rect(v,26,'#ff3155','LASER','#39e7ff',u16(v,22),u16(v,24));const maskBytes=(w*h+7)>>3,maskAt=102+jpegLen;if(a.byteLength>=maskAt+maskBytes*2){const bytes=new Uint8Array(a);greenImg=drawMask(greenCanvas,greenCtx,greenImg,bytes.subarray(maskAt,maskAt+maskBytes),w,h,0,255,85);laserImg=drawMask(laserCanvas,laserCtx,laserImg,bytes.subarray(maskAt+maskBytes,maskAt+maskBytes*2),w,h,255,49,85);}shown++;const now=performance.now();if(now-last>1000){fpsText=(1000*shown/(now-last)).toFixed(1)+' display FPS';last=now;shown=0;}const heightAt=maskAt+maskBytes*2;const heightMm=a.byteLength>=heightAt+2?u16(v,heightAt):0;const aeAt=heightAt+2;const hasAe=a.byteLength>=aeAt+8;const exp=hasAe?u16(v,aeAt):0;const brightV=hasAe?u16(v,aeAt+2):0;const darkV=hasAe?u16(v,aeAt+4):0;const hot=hasAe?u16(v,aeAt+6):0;const hasTrack=a.byteLength>=aeAt+14;const cands=hasTrack?new Uint8Array(a)[aeAt+8]:0;const tState=hasTrack?new Uint8Array(a)[aeAt+9]:0;const tFlags=hasTrack?new Uint8Array(a)[aeAt+10]:0;const toneOn=hasTrack?new Uint8Array(a)[aeAt+11]:0;const distQ4=hasTrack?u16(v,aeAt+12):0;const distPx=(distQ4/16).toFixed(1);const hasAeEx=a.byteLength>=aeAt+20;const sat=hasAeEx?u16(v,aeAt+14):0;const p20=hasAeEx?new Uint8Array(a)[aeAt+16]:0;const bloom=hasAeEx?u16(v,aeAt+18):0;showStats([fpsText,greenCount+' green detected',(flags&2)?'laser found':'laser not found',...centerLines(v,greenCount,flags),heightMm?'Height: '+heightMm+' mm':'Height: —',hasAe?'Exp: '+exp+'  bright/dark: '+brightV+'/'+darkV+'  hot: '+hot+'/1000':'Exp: —',hasAeEx?'Sat: '+sat+'/1000  p20: '+p20+'  bloom: '+bloom+'  tone: '+(toneOn?'on':'off'):'Sat: —',hasTrack?'Track: '+trackLabel(tState,tFlags)+'  cands='+cands+'  d='+distPx+'px':'Track: —']);}catch(e){if(!VIDEO.useAlt){VIDEO.useAlt=true;showStats(['Video port 81 unavailable — using same-origin /frame']);continue;}showStats([e.message]);await new Promise(r=>setTimeout(r,400));}}}
setTimeout(loop,400);

const motors=[1000,1000,1000,1000];
const scales=[1000,1000,1000,1000];
let master=1000,testOn=false,flightOn=false,autoOn=false,autoState='IDLE',autoOwner='NONE',autoLatch=false,autoModeStabilize=false,autoGreenReady=false,autoLaserReady=false,autoTrackingReady=false,fcArmed=false,linked=false,posting=false,ignoreSync=false,thrPct=0,thrPosting=false,thrDirty=false,lastRpm=[0,0,0,0],escTelem=false,lastSent=[1000,1000,1000,1000],pollFailStreak=0;
let autoPilotConnected=false,autoPilotSticksNeutral=false,autoPilotThrPct=1000,acqEnabled=false;
const STABILIZE_UI_DISABLED=true;
const el={link:document.getElementById('fcLink'),armed:document.getElementById('fcArmed'),test:document.getElementById('fcTest'),rpm:document.getElementById('fcRpm'),sent:document.getElementById('fcSent'),scales:document.getElementById('fcScales'),status:document.getElementById('fcStatus'),disarm:document.getElementById('btnDisarm'),master:document.getElementById('mMaster'),vMaster:document.getElementById('vMaster'),enable:document.getElementById('btnEnable'),stop:document.getElementById('btnStop'),m:[document.getElementById('m1'),document.getElementById('m2'),document.getElementById('m3'),document.getElementById('m4')],v:[document.getElementById('v1'),document.getElementById('v2'),document.getElementById('v3'),document.getElementById('v4')],s:[document.getElementById('s1'),document.getElementById('s2'),document.getElementById('s3'),document.getElementById('s4')],vs:[document.getElementById('vs1'),document.getElementById('vs2'),document.getElementById('vs3'),document.getElementById('vs4')],flLink:document.getElementById('flLink'),flMode:document.getElementById('flMode'),flArmed:document.getElementById('flArmed'),flFlight:document.getElementById('flFlight'),flThr:document.getElementById('flThr'),flRcPwm:document.getElementById('flRcPwm'),flMotOut:document.getElementById('flMotOut'),flEscRpm:document.getElementById('flEscRpm'),flEscCnt:document.getElementById('flEscCnt'),flAtt:document.getElementById('flAtt'),flStatus:document.getElementById('flStatus'),thr:document.getElementById('thrSlider'),thrVal:document.getElementById('thrVal'),thrMinus:document.getElementById('thrMinus'),thrPlus:document.getElementById('thrPlus'),btnFlight:document.getElementById('btnFlight'),btnArm:document.getElementById('btnArm'),btnFlightDisarm:document.getElementById('btnFlightDisarm'),btnThrZero:document.getElementById('btnThrZero'),autoState:document.getElementById('autoState'),autoOwner:document.getElementById('autoOwner'),autoMode:document.getElementById('autoMode'),autoGreenReady:document.getElementById('autoGreenReady'),autoLaserReady:document.getElementById('autoLaserReady'),btnGpBridge:document.getElementById('btnGpBridge'),gpStatus:document.getElementById('gpStatus'),gpCalStatus:document.getElementById('gpCalStatus'),gpAxes:document.getElementById('gpAxes'),gpNeutral:document.getElementById('gpNeutral'),gpRaw:document.getElementById('gpRaw'),mapR:document.getElementById('mapR'),mapP:document.getElementById('mapP'),mapT:document.getElementById('mapT'),mapY:document.getElementById('mapY'),invR:document.getElementById('invR'),invP:document.getElementById('invP'),invT:document.getElementById('invT'),invY:document.getElementById('invY'),detR:document.getElementById('detR'),detP:document.getElementById('detP'),detT:document.getElementById('detT'),detY:document.getElementById('detY'),btnGpCal:document.getElementById('btnGpCal'),btnGpReset:document.getElementById('btnGpReset'),autoCmd:document.getElementById('autoCmd'),autoStatus:document.getElementById('autoStatus'),btnAutoStart:document.getElementById('btnAutoStart'),btnPilotArm:document.getElementById('btnPilotArm'),pilotArmStatus:document.getElementById('pilotArmStatus'),btnAutoLand:document.getElementById('btnAutoLand'),btnAutoEstop:document.getElementById('btnAutoEstop'),btnAutoClear:document.getElementById('btnAutoClear'),btnAcqToggle:document.getElementById('btnAcqToggle'),acqWorkflowState:document.getElementById('acqWorkflowState'),acqGreenReady:document.getElementById('acqGreenReady'),acqLaserReady:document.getElementById('acqLaserReady'),acqHeight:document.getElementById('acqHeight'),acqOwner:document.getElementById('acqOwner'),acqState:document.getElementById('acqState'),acqGate:document.getElementById('acqGate'),btnAcqStart:document.getElementById('btnAcqStart'),btnAcqLand:document.getElementById('btnAcqLand'),btnAcqEstop:document.getElementById('btnAcqEstop'),btnAcqClear:document.getElementById('btnAcqClear')};
function clampMotor(v){return Math.max(1000,Math.min(2000,v|0))}
function clampScale(v){return Math.max(500,Math.min(1500,v|0))}
function clampThr(v){return Math.max(0,Math.min(1000,v|0))}
function pilotArmBlockReason(){if(!linked)return'FC link unavailable';if(testOn)return'motor test active';if(flightOn)return'manual flight panel active';if(!autoOn)return'pilot control session inactive';if(fcArmed)return'FC already armed';if(autoLatch)return'safety latch set';if(autoState!=='PILOT_MANUAL'||autoOwner!=='PILOT')return'controller does not own PILOT control';if(!autoModeStabilize)return'FC is not in STABILIZE';if(!autoPilotConnected)return'ESP has no fresh pilot input';if(!autoPilotSticksNeutral)return'center Roll/Pitch/Yaw sticks';if(autoPilotThrPct>50)return'lower throttle to 5% or less';return''}
function thrLabel(v){return (clampThr(v)/10).toFixed(1)+'%'}
function scaleLabel(v){return (clampScale(v)/1000).toFixed(2)+'×'}
function paint(){el.master.value=master;el.vMaster.textContent=master;for(let i=0;i<4;i++){el.m[i].value=motors[i];el.v[i].textContent=motors[i];el.s[i].value=scales[i];el.vs[i].textContent=scaleLabel(scales[i])}el.thr.value=thrPct;el.thrVal.textContent=thrLabel(thrPct);updateScalePills()}
function updateScalePills(){el.scales.textContent='Test scales: '+[0,1,2,3].map(i=>scaleLabel(scales[i])).join('/')}
function syncControls(){const canTest=!!(testOn&&linked&&!flightOn);el.master.disabled=!canTest;el.stop.disabled=!canTest;for(const s of el.m)s.disabled=!canTest;for(const s of el.s)s.disabled=!canTest;document.querySelectorAll('#fc [data-motor],#fc [data-master],#fc [data-scale]').forEach(b=>b.disabled=!canTest);el.enable.disabled=!!flightOn;el.enable.textContent=testOn?'Revoke Motor Test':'Authorize Motor Test';el.enable.className=testOn?'danger':'go';
const canFlight=!!(flightOn&&linked&&!testOn&&!autoOn&&!STABILIZE_UI_DISABLED);const canThr=!!(canFlight&&fcArmed);el.thr.disabled=!canThr;el.thrMinus.disabled=!canThr;el.thrPlus.disabled=!canThr;el.btnThrZero.disabled=!canThr;el.btnFlight.disabled=STABILIZE_UI_DISABLED||!!(testOn||autoOn);el.btnFlight.textContent=flightOn?'Revoke Flight':'Authorize Flight';el.btnFlight.className=flightOn?'danger':'go';el.btnArm.disabled=!(canFlight&&!fcArmed);el.btnArm.textContent=fcArmed?'ARMED':'ARM';el.btnFlightDisarm.disabled=!canFlight;const pilotArmBlock=pilotArmBlockReason();const canPilotArm=!pilotArmBlock;el.btnPilotArm.disabled=!canPilotArm;el.btnPilotArm.textContent=fcArmed?'FC ARMED':'Arm for Manual Flight';el.pilotArmStatus.textContent=canPilotArm?'Arm ready — confirmation required':'Arm blocked: '+pilotArmBlock;el.pilotArmStatus.className='pill '+(canPilotArm?'ok':(fcArmed?'ok':'warn'));const canAutoStart=!!(linked&&!testOn&&!flightOn&&!autoLatch&&autoTrackingReady&&fcArmed&&autoOn&&autoState==='PILOT_MANUAL'&&autoOwner==='PILOT');const canAutoLand=!!(autoOn&&autoState!=='EMERGENCY_STOP'&&autoState!=='LINK_LOSS_ABORT'&&autoState!=='IDLE'&&autoState!=='DISARMED');el.btnAutoStart.disabled=!canAutoStart;el.btnAutoLand.disabled=!canAutoLand;el.btnAutoEstop.disabled=false;el.btnAutoClear.disabled=!autoLatch;el.autoState.textContent='State: '+autoState+(autoLatch?' [LATCH]':'');el.autoState.className='pill '+(autoLatch?'bad':(autoOwner==='TRACKING'?'ok':(autoOwner==='PILOT'?'warn':'')));el.autoOwner.textContent='Owner: '+autoOwner;el.autoOwner.className='pill '+(autoOwner==='TRACKING'?'ok':(autoOwner==='PILOT'?'warn':''));const acqBlock=trackingStartBlockReason();const canAcqStart=!!(acqEnabled&&canAutoStart);el.btnAcqToggle.textContent=acqEnabled?'Disable Acquisition':'Enable Acquisition';el.btnAcqToggle.className=acqEnabled?'danger':'go';el.acqWorkflowState.textContent=acqEnabled?(canAutoStart?'Acquisition: ENABLED (READY)':'Acquisition: ENABLED (monitoring)'):'Acquisition: DISABLED';el.acqWorkflowState.className='pill '+(acqEnabled?(canAutoStart?'ok':'warn'):'');el.btnAcqStart.disabled=!canAcqStart;el.btnAcqLand.disabled=!canAutoLand;el.btnAcqEstop.disabled=false;el.btnAcqClear.disabled=!autoLatch;el.acqState.textContent='State: '+autoState+(autoLatch?' [LATCH]':'');el.acqState.className=el.autoState.className;el.acqOwner.textContent='Owner: '+autoOwner;el.acqOwner.className=el.autoOwner.className;el.acqGate.textContent=!acqEnabled?'Start gate: enable acquisition first':(canAutoStart?'Start gate: READY (400 mm tracking)':('Start gate: '+(acqBlock||'waiting')));el.acqGate.className='pill '+(canAcqStart?'ok':'warn')}
async function api(path,body){const opt={method:body?'POST':'GET',cache:'no-store',headers:{}};if(body){opt.headers['Content-Type']='application/json';opt.body=JSON.stringify(body)}let r;try{r=await fetch(path,opt)}catch(e){throw Error('NetworkError '+path+': '+(e&&e.message?e.message:'fetch failed'))}const t=await r.text();let j={};try{j=JSON.parse(t)}catch(e){if(!r.ok)throw Error(t||('HTTP '+r.status));throw Error('Bad JSON from '+path)}if(!r.ok)throw Error(j.error||t||('HTTP '+r.status));if(body&&j&&j.ok===false)throw Error(j.error||'Request failed');return j}
async function pushMotors(){if(!testOn||!linked||posting)return;posting=true;ignoreSync=true;try{await api('/api/fc/motors',{motors:motors.slice()})}catch(e){el.status.textContent='Status: '+e.message;el.status.className='pill bad'}finally{posting=false;setTimeout(()=>{ignoreSync=false},300)}}
async function pushScales(){if(!testOn||!linked||posting)return;posting=true;ignoreSync=true;try{await api('/api/fc/motor-scales',{scales:scales.slice()})}catch(e){el.status.textContent='Status: '+e.message;el.status.className='pill bad'}finally{posting=false;setTimeout(()=>{ignoreSync=false},300)}}
async function pushThr(){if(!flightOn||!linked||!fcArmed)return;if(thrPosting){thrDirty=true;return}thrPosting=true;ignoreSync=true;try{for(;;){if(!flightOn||!fcArmed){thrDirty=false;break}thrDirty=false;const send=thrPct;await api('/api/fc/throttle',{pct:send});if(!flightOn||!fcArmed){thrDirty=false;break}if(!thrDirty&&thrPct===send)break}}catch(e){el.flStatus.textContent='Status: '+e.message;el.flStatus.className='pill bad'}finally{thrPosting=false;thrDirty=false;setTimeout(()=>{ignoreSync=false},200)}}
function applyMaster(v){master=clampMotor(v);for(let i=0;i<4;i++)motors[i]=master;paint();pushMotors()}
function applyMotor(i,v){motors[i]=clampMotor(v);master=Math.min(...motors);paint();pushMotors()}
function applyScale(i,v){scales[i]=clampScale(v);paint();pushScales()}
function applyThr(v){if(STABILIZE_UI_DISABLED)return;thrPct=clampThr(v);paint();pushThr()}
el.master.addEventListener('input',()=>applyMaster(+el.master.value));
el.m.forEach((s,i)=>s.addEventListener('input',()=>applyMotor(i,+s.value)));
el.s.forEach((s,i)=>s.addEventListener('input',()=>applyScale(i,+s.value)));
document.querySelectorAll('#fc [data-master]').forEach(b=>b.addEventListener('click',()=>applyMaster(master+(+b.dataset.master))));
document.querySelectorAll('#fc [data-motor]').forEach(b=>b.addEventListener('click',()=>{const i=(+b.dataset.motor)-1;applyMotor(i,motors[i]+(+b.dataset.delta))}));
document.querySelectorAll('#fc [data-scale]').forEach(b=>b.addEventListener('click',()=>{const i=(+b.dataset.scale)-1;applyScale(i,scales[i]+(+b.dataset.delta))}));
el.thr.addEventListener('input',()=>applyThr(+el.thr.value));
el.thrMinus.addEventListener('click',()=>applyThr(thrPct-10));
el.thrPlus.addEventListener('click',()=>applyThr(thrPct+10));
el.btnThrZero.addEventListener('click',()=>applyThr(0));
el.disarm.addEventListener('click',async()=>{try{await api('/api/fc/disarm',{});testOn=false;flightOn=false;fcArmed=false;thrPct=0;master=1000;motors.fill(1000);paint();syncControls()}catch(e){alert(e.message)}});
el.enable.addEventListener('click',async()=>{try{if(!testOn){if(!linked){alert('FC link offline');return}if(flightOn){alert('Revoke flight first');return}if(autoOn){alert('Stop autonomous flight first');return}if(!confirm('Props OFF. Authorize motor test?'))return;await api('/api/fc/motor-test',{enable:true});testOn=true;await pushScales()}else{await api('/api/fc/motor-test',{enable:false});testOn=false;master=1000;motors.fill(1000);paint()}syncControls()}catch(e){testOn=false;syncControls();alert(e.message)}});
el.stop.addEventListener('click',async()=>{master=1000;motors.fill(1000);paint();try{await api('/api/fc/stop',{})}catch(e){alert(e.message)}});
el.btnFlight.addEventListener('click',async()=>{if(STABILIZE_UI_DISABLED)return;try{if(!flightOn){if(!linked){alert('FC link offline');return}if(testOn){alert('Revoke motor test first');return}if(autoOn){alert('Stop autonomous flight first');return}if(!confirm('Authorize STABILIZE flight?\n\nArduPilot will mix motors. Throttle starts at 0%. Explicit ARM required.\nProps off until arm/comms verified.'))return;await api('/api/fc/flight',{enable:true});flightOn=true;thrPct=0;thrDirty=false;paint();syncControls()}else{thrPct=0;thrDirty=false;flightOn=false;paint();syncControls();try{await api('/api/fc/flight',{enable:false});fcArmed=false;thrPct=0;thrDirty=false;paint();syncControls()}catch(e){thrPct=0;thrDirty=false;flightOn=false;paint();syncControls();alert('FORCE DISARM FAILED: '+e.message);}}}catch(e){flightOn=false;thrPct=0;thrDirty=false;syncControls();alert(e.message)}});
el.btnPilotArm.addEventListener('click',async()=>{unlockReadyTone();if(!confirm('Arm the flight controller for manual STABILIZE flight? The motors may start spinning. Keep clear of the propellers. Confirm the aircraft is clear and the Taranis throttle is fully low.'))return;try{await api('/api/auto/pilot-arm',{});fcArmed=true;syncControls()}catch(e){alert(e.message);syncControls()}});
function trackingStartBlockReason(){if(!linked)return'FC link offline';if(flightOn||testOn)return'manual flight panel or motor test is active';if(autoLatch)return'safety latch is set';if(!autoModeStabilize)return'FC must report STABILIZE';if(!autoOn||autoState!=='PILOT_MANUAL'||autoOwner!=='PILOT'||!fcArmed)return'arm and fly manually in PILOT control first';if(!autoGreenReady)return'green object is not ready';if(!autoLaserReady)return'laser height is not ready';if(!autoTrackingReady)return'center controller sticks before starting';return''}
async function startObjectTracking(fromController){const reason=trackingStartBlockReason();if(reason){if(fromController){el.autoStatus.textContent='Status: Controller start ignored — '+reason;return}alert(reason);return}if(!fromController&&!confirm('Start OBJECT TRACKING in STABILIZE?\n\n5 s exposure settle → green X/Y centre + 400 mm laser height.\nNo auto-arm or auto-takeoff. Move any joystick stick to immediately take PILOT control.\nLand / Emergency Disarm have no confirm.'))return;try{await api('/api/auto/start',{});autoOn=true;syncControls()}catch(e){syncControls();if(fromController)el.autoStatus.textContent='Status: Controller start failed — '+e.message;else alert(e.message)}}
async function landDrone(){try{await api('/api/auto/land',{});syncControls()}catch(e){alert(e.message)}}
async function emergencyDisarm(){autoOn=false;autoLatch=true;autoState='EMERGENCY_STOP';syncControls();try{await api('/api/auto/emergency-stop',{});}catch(e){alert(e.message)}}
async function clearSafetyLatch(){try{await api('/api/auto/clear-latch',{});autoLatch=false;autoState='IDLE';syncControls()}catch(e){alert(e.message)}}
el.btnAutoStart.addEventListener('click',()=>startObjectTracking(false));
el.btnAutoLand.addEventListener('click',landDrone);
el.btnAutoEstop.addEventListener('click',emergencyDisarm);
el.btnAutoClear.addEventListener('click',clearSafetyLatch);
el.btnAcqToggle.addEventListener('click',()=>{acqEnabled=!acqEnabled;syncControls()});
el.btnAcqStart.addEventListener('click',()=>{if(!acqEnabled)return;startObjectTracking(false)});
el.btnAcqLand.addEventListener('click',landDrone);
el.btnAcqEstop.addEventListener('click',emergencyDisarm);
el.btnAcqClear.addEventListener('click',clearSafetyLatch);
el.btnArm.addEventListener('click',async()=>{if(STABILIZE_UI_DISABLED)return;try{if(!confirm('ARM in STABILIZE? Throttle must stay at 0% until ready.'))return;thrPct=0;paint();await api('/api/fc/arm',{arm:true});thrPct=0;fcArmed=true;paint();syncControls();try{await api('/api/fc/throttle',{pct:0})}catch(e){}}catch(e){alert(e.message)}});
el.btnFlightDisarm.addEventListener('click',async()=>{if(STABILIZE_UI_DISABLED)return;try{thrPct=0;paint();await api('/api/fc/arm',{arm:false});fcArmed=false;syncControls()}catch(e){alert(e.message)}});
async function pollFc(){while(true){try{const s=await api('/api/fc/status');pollFailStreak=0;linked=!!s.fc_connected;testOn=!!s.motor_test_enabled;flightOn=!!s.flight_enabled;autoOn=!!s.auto_enabled;fcArmed=!!s.fc_armed;escTelem=!!s.esc_telem_valid;lastRpm=Array.isArray(s.esc_rpm)?s.esc_rpm.map(x=>x|0):[0,0,0,0];const escCnt=Array.isArray(s.esc_count)?s.esc_count.map(x=>x|0):[0,0,0,0];
el.link.textContent='Link: '+(linked?(s.fc_variant||'OK'):'offline');el.link.className='pill '+(linked?'ok':'bad');el.armed.textContent='FC ARM: '+(s.fc_armed?'ARMED':'disarmed');el.armed.className='pill '+(s.fc_armed?'warn':'ok');el.test.textContent='Motor test: '+(testOn?'ON':'locked');el.test.className='pill '+(testOn?'warn':'');
el.rpm.textContent=escTelem?('eRPM ESC1-4: '+lastRpm.join('/')):'eRPM: — (stale/missing)';el.rpm.className='pill '+(escTelem?'ok':'');
const sent=Array.isArray(s.motors_sent)?s.motors_sent:[0,0,0,0];lastSent=sent.map(x=>x|0);el.sent.textContent='Sent PWM: '+(sent[0]|0)+'/'+(sent[1]|0)+'/'+(sent[2]|0)+'/'+(sent[3]|0);
updateScalePills();
el.status.textContent='Status: '+(s.status||'—');el.status.className='pill '+(linked?'':'bad');
el.flLink.textContent='Link: '+(linked?(s.fc_variant||'OK'):'offline');el.flLink.className='pill '+(linked?'ok':'bad');el.flMode.textContent='Mode: '+(s.flight_mode||'—');el.flMode.className='pill '+(s.flight_mode==='STABILIZE'?'ok':'');el.flArmed.textContent='ARM: '+(s.fc_armed?'ARMED':'disarmed');el.flArmed.className='pill '+(s.fc_armed?'warn':'ok');el.flFlight.textContent='Flight: '+(flightOn?'ON':'locked');el.flFlight.className='pill '+(flightOn?'warn':'');el.flThr.textContent='RC thr: '+thrLabel(s.throttle_pct|0);el.flRcPwm.textContent='RC µs: '+(s.rc_thr_pwm|0);const mo=Array.isArray(s.motor_out)?s.motor_out:[0,0,0,0];el.flMotOut.textContent='Motors: '+(mo[0]|0)+'/'+(mo[1]|0)+'/'+(mo[2]|0)+'/'+(mo[3]|0);el.flEscRpm.textContent=escTelem?('ESC eRPM: '+lastRpm.join('/')):'ESC eRPM: —';el.flEscRpm.className='pill '+(escTelem?'ok':'');el.flEscCnt.textContent='ESC cnt: '+escCnt.join('/');el.flAtt.textContent='R/P/Y: '+(Number(s.roll_deg||0).toFixed(1))+' / '+(Number(s.pitch_deg||0).toFixed(1))+' / '+(Number(s.yaw_deg||0).toFixed(1));el.flStatus.textContent='Status: '+(s.status||'—');el.flStatus.className='pill '+(linked?'':'bad');
function applyAutoStatus(a){autoOn=!!a.session_active;autoLatch=!!(a.emergency_latched||a.link_loss_latched);autoState=a.state_name||'IDLE';autoOwner=a.owner_name||a.owner||'NONE';autoModeStabilize=!!a.fc_mode_stabilize;autoGreenReady=!!a.green_trusted;autoLaserReady=!!a.laser_trusted;autoTrackingReady=!!a.tracking_ready;autoPilotConnected=!!a.pilot_connected;autoPilotSticksNeutral=!!a.sticks_neutral;autoPilotThrPct=Number(a.pilot_thr_pct??1000);updateReadyTone();el.autoMode.textContent='FC Mode: '+(autoModeStabilize?'STABILIZE':'NOT STABILIZE');el.autoMode.className='pill '+(autoModeStabilize?'ok':'bad');el.autoGreenReady.textContent='Green object detected: '+(autoGreenReady?'READY':'NO');el.autoGreenReady.className='pill '+(autoGreenReady?'ok':'warn');const hStr=(a.height_cm!=null&&isFinite(a.height_cm))?(' ('+Number(a.height_cm).toFixed(1)+' cm)'):'';el.autoLaserReady.textContent='Laser height detected: '+(autoLaserReady?('READY'+hStr):'NO');el.autoLaserReady.className='pill '+(autoLaserReady?'ok':'warn');el.acqGreenReady.textContent='Green detected: '+(autoGreenReady?'READY':'NO');el.acqGreenReady.className='pill '+(autoGreenReady?'ok':'warn');el.acqLaserReady.textContent='Laser detected: '+(autoLaserReady?'READY':'NO');el.acqLaserReady.className='pill '+(autoLaserReady?'ok':'warn');const hMm=(a.height_cm!=null&&isFinite(a.height_cm)&&Number(a.height_cm)>0)?(Math.round(Number(a.height_cm)*10)+' mm'):'—';el.acqHeight.textContent='Live laser height: '+hMm;el.acqHeight.className='pill '+(autoLaserReady?'ok':'');el.autoCmd.textContent='Cmd: thr '+(Number(a.thr_pct_cmd||0)/10).toFixed(1)+'% R/P '+(Number(a.roll_cmd_deg||0).toFixed(1))+'/'+(Number(a.pitch_cmd_deg||0).toFixed(1));el.autoStatus.textContent='Status: '+(a.status||'—')}
if(s.auto&&typeof s.auto==='object'){applyAutoStatus(s.auto)}else{try{applyAutoStatus(await api('/api/auto/status'))}catch(e){}}
syncControls();if(!ignoreSync&&!posting&&testOn&&Array.isArray(s.motors)){for(let i=0;i<4;i++){motors[i]=clampMotor(s.motors[i]||1000);if(Array.isArray(s.motor_scale))scales[i]=clampScale(s.motor_scale[i]||1000)}master=clampMotor(s.master||Math.min(...motors));paint()}if(!ignoreSync&&!thrPosting&&flightOn){thrPct=fcArmed?clampThr(s.throttle_pct|0):0;paint()}paint()}catch(e){pollFailStreak++;const soft=pollFailStreak<3;el.status.textContent='Status: '+e.message;el.flStatus.textContent='Status: '+e.message;if(!soft){linked=false;testOn=false;flightOn=false;autoOn=false;escTelem=false;el.link.textContent='Link: error';el.link.className='pill bad';el.flLink.textContent='Link: error';el.flLink.className='pill bad';syncControls()}else{el.link.textContent='Link: retry';el.link.className='pill warn';el.flLink.textContent='Link: retry';el.flLink.className='pill warn'}}await new Promise(r=>setTimeout(r,400))}}
function clampAxis(v){return Math.max(-1,Math.min(1,Number.isFinite(v)?v:0))}
function axisToPwm(v,inv){const x=inv?-clampAxis(v):clampAxis(v);return Math.max(1000,Math.min(2000,Math.round(1500+x*500)))}
function axisToThr(v,inv){const x=inv?-clampAxis(v):clampAxis(v);return Math.max(0,Math.min(1000,Math.round((x+1)*500)))}
let gpPosting=false,gpWasTx=false,gpConfirmed=false,gpDetectCh=null,gpDetectBase=null,gpLastId='';
let bridgeExtReady=false,bridgeConnected=false,bridgeRawAxes=[],bridgeAxisCount=0,bridgeDeviceGuid='',bridgeTxActive=false;
const gpMap={r:-1,p:-1,t:-1,y:-1,invR:false,invP:false,invT:false,invY:false};
const GP_STORE='gld_gp_map_v1';
const gpTrackSwitchStatus=document.getElementById('gpTrackSwitchStatus'),gpToneStatus=document.getElementById('gpToneStatus');
let audioContext=null,audioUnlocked=false,readyToneLatched=false;
let trackingSwitchStartRequested=false,trackingSwitchDisableRequested=false;
const BRIDGE_PAGE_SRC='gld-taranis-page',BRIDGE_EXT_SRC='gld-taranis-ext';
function gpControls(){return [el.mapR,el.mapP,el.mapT,el.mapY,el.invR,el.invP,el.invT,el.invY,el.detR,el.detP,el.detT,el.detY,el.btnGpReset]}
function syncGpMapUi(){el.mapR.value=String(gpMap.r);el.mapP.value=String(gpMap.p);el.mapT.value=String(gpMap.t);el.mapY.value=String(gpMap.y);el.invR.checked=!!gpMap.invR;el.invP.checked=!!gpMap.invP;el.invT.checked=!!gpMap.invT;el.invY.checked=!!gpMap.invY}
function loadGpMap(id){try{const raw=localStorage.getItem(GP_STORE);if(!raw)return false;const d=JSON.parse(raw);if(d&&d.id===id){gpMap.r=d.r|0;gpMap.p=d.p|0;gpMap.t=d.t|0;gpMap.y=d.y|0;gpMap.invR=!!d.invR;gpMap.invP=!!d.invP;gpMap.invT=!!d.invT;gpMap.invY=!!d.invY;syncGpMapUi();return true}}catch(e){}return false}
function saveGpMap(id){try{localStorage.setItem(GP_STORE,JSON.stringify({id:id||'',r:gpMap.r,p:gpMap.p,t:gpMap.t,y:gpMap.y,invR:gpMap.invR,invP:gpMap.invP,invT:gpMap.invT,invY:gpMap.invY}))}catch(e){}}
function playReadyTone(){if(!audioUnlocked||!audioContext)return;try{const o=audioContext.createOscillator(),g=audioContext.createGain(),t=audioContext.currentTime;o.type='sine';o.frequency.setValueAtTime(880,t);g.gain.setValueAtTime(0.0001,t);g.gain.exponentialRampToValueAtTime(0.12,t+0.015);g.gain.exponentialRampToValueAtTime(0.0001,t+0.20);o.connect(g);g.connect(audioContext.destination);o.start(t);o.stop(t+0.21)}catch(e){}}
function updateReadyTone(){if(!autoTrackingReady){readyToneLatched=false;return}if(!readyToneLatched&&audioUnlocked){readyToneLatched=true;playReadyTone();gpToneStatus.textContent='Ready tone: enabled';gpToneStatus.className='pill ok'}}
function unlockReadyTone(){try{const C=window.AudioContext||window.webkitAudioContext;if(!C){gpToneStatus.textContent='Ready tone: unavailable';gpToneStatus.className='pill warn';return}if(!audioContext)audioContext=new C();audioUnlocked=true;if(audioContext.state==='suspended')audioContext.resume();gpToneStatus.textContent='Ready tone: enabled';gpToneStatus.className='pill ok';updateReadyTone()}catch(e){gpToneStatus.textContent='Ready tone: unavailable';gpToneStatus.className='pill warn'}}
function gpMapDistinct(nAxes){const a=[gpMap.r,gpMap.p,gpMap.t,gpMap.y];return a.every(i=>i>=0&&i<nAxes)&&new Set(a).size===4}
function postBridge(msg){window.postMessage(Object.assign({source:BRIDGE_PAGE_SRC},msg),location.origin)}
function sendBridgeMapIfValid(){if(!bridgeConnected)return;if(gpMapDistinct(bridgeAxisCount)){postBridge({type:'set_map',map:{roll:gpMap.r,pitch:gpMap.p,throttle:gpMap.t,yaw:gpMap.y,inv_roll:!!gpMap.invR,inv_pitch:!!gpMap.invP,inv_throttle:!!gpMap.invT,inv_yaw:!!gpMap.invY}})}else{postBridge({type:'lock_tx'})}}
function syncBridgeBtn(){el.btnGpBridge.disabled=!bridgeExtReady;el.btnGpBridge.textContent=bridgeConnected?'Disconnect Controller':'Connect Controller';el.btnGpBridge.className=bridgeConnected?'danger':'go'}
function lockGpTx(why){if(bridgeExtReady){bridgeTxActive=false;if(bridgeConnected)postBridge({type:'lock_tx'})}else if(gpConfirmed||gpWasTx){gpConfirmed=false;if(gpWasTx){gpWasTx=false;sendPilot({connected:false,roll_pwm:1500,pitch_pwm:1500,yaw_pwm:1500,thr_pct:0})}}el.gpCalStatus.textContent='Control TX: LOCKED ('+why+')';el.gpCalStatus.className='pill warn'}
async function sendPilot(payload){if(gpPosting)return;gpPosting=true;try{await api('/api/auto/pilot',payload)}catch(e){}finally{gpPosting=false}}
function initGamepad(){
const hasApi=(typeof navigator!=='undefined'&&typeof navigator.getGamepads==='function');
const secure=!!window.isSecureContext;
function onMapEdit(){gpMap.r=Number(el.mapR.value);gpMap.p=Number(el.mapP.value);gpMap.t=Number(el.mapT.value);gpMap.y=Number(el.mapY.value);gpMap.invR=!!el.invR.checked;gpMap.invP=!!el.invP.checked;gpMap.invT=!!el.invT.checked;gpMap.invY=!!el.invY.checked;gpDetectCh=null;lockGpTx('mapping changed — verify neutral + low thr');if(bridgeConnected)sendBridgeMapIfValid()}
[el.mapR,el.mapP,el.mapT,el.mapY,el.invR,el.invP,el.invT,el.invY].forEach(c=>c.addEventListener('change',onMapEdit));
[['r',el.detR,'RC1 Roll'],['p',el.detP,'RC2 Pitch'],['t',el.detT,'RC3 Thr'],['y',el.detY,'RC4 Yaw']].forEach(([ch,btn,lbl])=>{btn.addEventListener('click',()=>{if(bridgeConnected){if(!bridgeRawAxes.length)return;gpDetectCh=ch;gpDetectBase=bridgeRawAxes.slice();lockGpTx('move '+lbl+' stick now...');return}let pads=[];try{pads=navigator.getGamepads?Array.from(navigator.getGamepads()):[]}catch(e){}const gp=pads.find(p=>p&&p.connected&&Array.isArray(p.axes));if(!gp)return;gpDetectCh=ch;gpDetectBase=Array.from(gp.axes).map(clampAxis);lockGpTx('move '+lbl+' stick now...')})});
el.btnGpReset.addEventListener('click',()=>{gpMap.r=gpMap.p=gpMap.t=gpMap.y=-1;gpMap.invR=gpMap.invP=gpMap.invT=gpMap.invY=false;gpDetectCh=null;syncGpMapUi();saveGpMap(bridgeDeviceGuid||gpLastId);lockGpTx('map axes & calibrate')});
el.btnGpBridge.addEventListener('click',()=>{unlockReadyTone();if(!bridgeExtReady)return;if(bridgeConnected){postBridge({type:'disconnect'})}else{el.gpStatus.textContent='Controller: launching LibreWolf native helper…';el.gpStatus.className='pill warn';postBridge({type:'connect'})}});
el.btnGpCal.addEventListener('click',()=>{unlockReadyTone();if(bridgeConnected){if(!gpMapDistinct(bridgeAxisCount))return;saveGpMap(bridgeDeviceGuid||gpLastId);postBridge({type:'confirm_tx'});return}let pads=[];try{pads=navigator.getGamepads?Array.from(navigator.getGamepads()):[]}catch(e){}const gp=pads.find(p=>p&&p.connected&&Array.isArray(p.axes));if(!gp||!gpMapDistinct(gp.axes.length))return;const r=axisToPwm(gp.axes[gpMap.r],gpMap.invR),p=axisToPwm(gp.axes[gpMap.p],gpMap.invP),t=axisToThr(gp.axes[gpMap.t],gpMap.invT),y=axisToPwm(gp.axes[gpMap.y],gpMap.invY);const neutral=(Math.abs(r-1500)<=40&&Math.abs(p-1500)<=40&&Math.abs(y-1500)<=40);if(!neutral||t>50){lockGpTx('center R/P/Y & set Thr <= 5%');return}gpConfirmed=true;saveGpMap(gp.id);el.gpCalStatus.textContent='Control TX: ACTIVE (STABILIZE RC override)';el.gpCalStatus.className='pill ok'});

window.addEventListener('message',ev=>{
if(ev.source!==window||ev.origin!==location.origin)return;
const d=ev.data;if(!d||typeof d!=='object'||d.source!==BRIDGE_EXT_SRC)return;
if(d.type==='ext_ready'){
bridgeExtReady=true;syncBridgeBtn();
if(!bridgeConnected){el.gpStatus.textContent='Controller: LibreWolf helper ready — click Connect Controller';el.gpStatus.className='pill warn';el.gpCalStatus.textContent='Control TX: LOCKED (click Connect Controller)';el.gpCalStatus.className='pill warn'}
return;
}
if(d.type==='host_status'){
bridgeConnected=!!d.host_connected;bridgeTxActive=!!d.tx_active;syncBridgeBtn();
if(gpDetectCh){const detectLabels={r:'Roll',p:'Pitch',t:'Throttle',y:'Yaw'};el.gpCalStatus.textContent='Control TX: LOCKED — Detecting '+(detectLabels[gpDetectCh]||'axis')+': move that stick now';el.gpCalStatus.className='pill warn'}
else if(d.message){el.gpCalStatus.textContent=(bridgeTxActive?'Control TX: ACTIVE — ':'Control TX: LOCKED — ')+d.message;el.gpCalStatus.className='pill '+(bridgeTxActive?'ok':'warn')}
if(d.device_connected){el.gpStatus.textContent='Controller: helper connected ('+String(d.device_name||'USB').slice(0,28)+')';el.gpStatus.className='pill ok'}
else if(bridgeConnected){el.gpStatus.textContent='Controller: helper running (plug USB Taranis)';el.gpStatus.className='pill warn'}
return;
}
if(d.type==='host_disconnected'){
bridgeConnected=false;bridgeTxActive=false;bridgeRawAxes=[];bridgeAxisCount=0;gpDetectCh=null;trackingSwitchStartRequested=false;trackingSwitchDisableRequested=false;syncBridgeBtn();gpTrackSwitchStatus.textContent='Waiting for controller';gpTrackSwitchStatus.className='pill warn';
gpControls().forEach(c=>c.disabled=true);el.btnGpCal.disabled=true;
el.gpStatus.textContent='Controller: helper disconnected ('+(d.reason||'stopped')+')';el.gpStatus.className='pill warn';
el.gpCalStatus.textContent='Control TX: LOCKED (helper disconnected)';el.gpCalStatus.className='pill warn';
el.gpAxes.textContent='Assigned RC1-4: —';el.gpNeutral.textContent='Sticks: —';el.gpRaw.textContent='Raw axes: —';
return;
}
if(d.type==='error'){
el.gpCalStatus.textContent='Control TX: ERROR — '+(d.error||'helper error');el.gpCalStatus.className='pill bad';
return;
}
if(d.type==='axes'){
bridgeConnected=true;bridgeTxActive=!!d.tx_active;syncBridgeBtn();
bridgeAxisCount=Number(d.axis_count||0);
bridgeRawAxes=Array.isArray(d.raw_axes)?d.raw_axes.map(clampAxis):[];
if(!d.device_connected||bridgeAxisCount<4){
gpControls().forEach(c=>c.disabled=true);el.btnGpCal.disabled=true;gpTrackSwitchStatus.textContent='Controller axes unavailable';gpTrackSwitchStatus.className='pill warn';
el.gpStatus.textContent='Controller: helper running — no >=4-axis USB Taranis detected';el.gpStatus.className='pill warn';
el.gpRaw.textContent='Raw axes: —';el.gpAxes.textContent='Assigned RC1-4: —';el.gpNeutral.textContent='Sticks: —';
return;
}
gpControls().forEach(c=>c.disabled=false);
const gid=String(d.device_guid||d.device_name||'usb');
if(gid!==bridgeDeviceGuid){bridgeDeviceGuid=gid;gpLastId=gid;if(loadGpMap(gid)){sendBridgeMapIfValid()}else{lockGpTx('map 4 distinct axes & confirm neutral + low thr')}}
el.gpStatus.textContent='Controller: helper connected ('+String(d.device_name||'USB').slice(0,28)+')';el.gpStatus.className='pill ok';
el.gpRaw.textContent='Raw axes: '+bridgeRawAxes.map((v,i)=>'A'+i+'='+v.toFixed(2)).join(' ');
if(gpDetectCh&&gpDetectBase){
let best=-1,bestD=0.35;
for(let i=0;i<bridgeRawAxes.length;i++){const df=Math.abs(bridgeRawAxes[i]-(gpDetectBase[i]||0));if(df>bestD){bestD=df;best=i}}
if(best>=0){gpMap[gpDetectCh]=best;gpDetectCh=null;gpDetectBase=null;syncGpMapUi();lockGpTx('assigned A'+best+' — confirm neutral + low thr');sendBridgeMapIfValid()}
}
const trackAxis=bridgeRawAxes.length>6?bridgeRawAxes[6]:NaN;
const trackSwitch=trackAxis>=0.5?1:(trackAxis<=-0.5?0:null);
if(trackSwitch===null){gpTrackSwitchStatus.textContent='A6 near center ('+trackAxis.toFixed(2)+')';gpTrackSwitchStatus.className='pill warn'}
else if(trackSwitch===0){gpTrackSwitchStatus.textContent='OFF · A6 '+trackAxis.toFixed(2);gpTrackSwitchStatus.className='pill warn';trackingSwitchStartRequested=false;
if(['EXPOSURE_WAIT_5S','ACTIVE_VISUAL_TRACKING','TARGET_RECOVERY_20S'].includes(autoState)&&autoOwner==='TRACKING'&&!trackingSwitchDisableRequested){trackingSwitchDisableRequested=true;api('/api/auto/pilot-takeover',{}).then(()=>{autoOwner='PILOT';autoState='PILOT_MANUAL';syncControls();gpTrackSwitchStatus.textContent='OFF · PILOT control'}).catch(e=>{gpTrackSwitchStatus.textContent='OFF · takeover failed: '+e.message;gpTrackSwitchStatus.className='pill bad'})}}
else{gpTrackSwitchStatus.textContent='ON · A6 '+trackAxis.toFixed(2);gpTrackSwitchStatus.className='pill ok';trackingSwitchDisableRequested=false;
if(!trackingSwitchStartRequested&&bridgeTxActive){const startBlock=trackingStartBlockReason();if(!startBlock){trackingSwitchStartRequested=true;startObjectTracking(true)}else{gpTrackSwitchStatus.textContent='ON · '+startBlock;gpTrackSwitchStatus.className='pill warn'}}}
const a=d.assigned;
if(!a||!gpMapDistinct(bridgeAxisCount)){
el.gpAxes.textContent='Assigned RC1-4: unmapped / duplicate axes';el.gpNeutral.textContent='Sticks: —';el.gpNeutral.className='pill';el.btnGpCal.disabled=true;
return;
}
const neutral=!!d.neutral,thrLow=!!d.thr_low;
el.gpAxes.textContent='Assigned RC1-4: R(A'+gpMap.r+')='+a.roll_pwm+' P(A'+gpMap.p+')='+a.pitch_pwm+' T(A'+gpMap.t+')='+(a.thr_pct/10).toFixed(1)+'% Y(A'+gpMap.y+')='+a.yaw_pwm;
el.gpNeutral.textContent='Sticks: '+(neutral?'R/P/Y NEUTRAL':'R/P/Y MOVED')+(thrLow?' · Thr LOW':' · Thr '+(a.thr_pct/10).toFixed(0)+'%');
el.gpNeutral.className='pill '+(neutral?'ok':'warn');
el.btnGpCal.disabled=bridgeTxActive||!(neutral&&thrLow);
if(bridgeTxActive){
el.gpCalStatus.textContent=d.esp_tx_ok?'Control TX: ACTIVE (helper -> ESP 20 Hz)':'Control TX: ACTIVE (ESP: '+(d.esp_tx_msg||'waiting')+')';
el.gpCalStatus.className='pill '+(d.esp_tx_ok?'ok':'warn');
}else if(!gpDetectCh){
el.gpCalStatus.textContent=neutral&&thrLow?'Control TX: LOCKED (press Confirm Mapping & Neutral)':'Control TX: LOCKED (center R/P/Y & set Thr <= 5%)';
el.gpCalStatus.className='pill warn';
}
}
});
postBridge({type:'page_hello'});
syncBridgeBtn();

if(!hasApi||!secure){
el.gpStatus.textContent='Controller: browser Gamepad API unavailable on '+location.origin+' — use LibreWolf helper (install.ps1 + add-on)';
el.gpStatus.className='pill warn';
el.gpCalStatus.textContent='Control TX: LOCKED (load LibreWolf extension & click Connect Controller)';
el.gpCalStatus.className='pill warn';
el.gpAxes.textContent='Assigned RC1-4: —';
el.gpNeutral.textContent='Sticks: —';
el.gpRaw.textContent='Raw axes: —';
return;
}
el.gpStatus.textContent='Controller: disconnected (plug USB Taranis & move a stick)';
el.gpStatus.className='pill warn';
window.addEventListener('gamepaddisconnected',()=>{if(bridgeExtReady)return;el.gpStatus.textContent='Controller: disconnected';el.gpStatus.className='pill warn';el.gpAxes.textContent='Assigned RC1-4: —';el.gpNeutral.textContent='Sticks: —';el.gpRaw.textContent='Raw axes: —';gpDetectCh=null;gpControls().forEach(c=>c.disabled=true);el.btnGpCal.disabled=true;lockGpTx('controller disconnected')});
setInterval(()=>{
if(bridgeExtReady)return;
let pads=[];try{pads=navigator.getGamepads?Array.from(navigator.getGamepads()):[]}catch(e){el.gpStatus.textContent='Controller: unavailable ('+(e&&e.message?e.message:'access blocked')+')';el.gpStatus.className='pill bad';return}
const gp=pads.find(p=>p&&p.connected&&Array.isArray(p.axes)&&p.axes.length>=4);
if(!gp){
gpControls().forEach(c=>c.disabled=true);el.btnGpCal.disabled=true;
if(gpWasTx||gpConfirmed){lockGpTx('controller disconnected')}
return;
}
gpControls().forEach(c=>c.disabled=false);
if(gp.id!==gpLastId){gpLastId=gp.id;gpConfirmed=false;loadGpMap(gp.id);lockGpTx('verify mapping, neutral R/P/Y & Thr <= 5%')}
el.gpStatus.textContent='Controller: connected ('+(gp.id||'USB').slice(0,28)+')';
el.gpStatus.className='pill ok';
const rawParts=[];for(let i=0;i<Math.min(8,gp.axes.length);i++)rawParts.push('A'+i+'='+clampAxis(gp.axes[i]).toFixed(2));
el.gpRaw.textContent='Raw axes: '+rawParts.join(' ');
if(gpDetectCh&&gpDetectBase){
let best=-1,bestD=0.35;
for(let i=0;i<Math.min(8,gp.axes.length);i++){const d=Math.abs(clampAxis(gp.axes[i])-(gpDetectBase[i]||0));if(d>bestD){bestD=d;best=i}}
if(best>=0){gpMap[gpDetectCh]=best;gpDetectCh=null;gpDetectBase=null;syncGpMapUi();lockGpTx('assigned A'+best+' — confirm neutral + low thr')}
}
if(!gpMapDistinct(gp.axes.length)){
el.gpAxes.textContent='Assigned RC1-4: unmapped / duplicate axes';
el.gpNeutral.textContent='Sticks: —';el.gpNeutral.className='pill';
el.btnGpCal.disabled=true;
if(gpConfirmed||gpWasTx)lockGpTx('map 4 distinct axes');
return;
}
const r=axisToPwm(gp.axes[gpMap.r],gpMap.invR),p=axisToPwm(gp.axes[gpMap.p],gpMap.invP),t=axisToThr(gp.axes[gpMap.t],gpMap.invT),y=axisToPwm(gp.axes[gpMap.y],gpMap.invY);
const neutral=(Math.abs(r-1500)<=40&&Math.abs(p-1500)<=40&&Math.abs(y-1500)<=40);
const thrLow=(t<=50);
el.gpAxes.textContent='Assigned RC1-4: R(A'+gpMap.r+')='+r+' P(A'+gpMap.p+')='+p+' T(A'+gpMap.t+')='+(t/10).toFixed(1)+'% Y(A'+gpMap.y+')='+y;
el.gpNeutral.textContent='Sticks: '+(neutral?'R/P/Y NEUTRAL':'R/P/Y MOVED')+(thrLow?' · Thr LOW':' · Thr '+(t/10).toFixed(0)+'%');
el.gpNeutral.className='pill '+(neutral?'ok':'warn');
el.btnGpCal.disabled=gpConfirmed||!(neutral&&thrLow);
if(!gpConfirmed){
if(!gpDetectCh){el.gpCalStatus.textContent=neutral&&thrLow?'Control TX: LOCKED (press Confirm Mapping & Neutral)':'Control TX: LOCKED (center R/P/Y & set Thr <= 5%)';el.gpCalStatus.className='pill warn'}
return;
}
if(linked&&!testOn&&!flightOn&&!autoLatch){gpWasTx=true;sendPilot({connected:true,roll_pwm:r,pitch_pwm:p,yaw_pwm:y,thr_pct:t})}
},50);
}
paint();syncControls();initGamepad();setTimeout(pollFc,500);
</script></body></html>)HTML";

const char APPLE_CAPTIVE_HTML[] =
    "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>";

void put_u16(uint8_t *dst, size_t offset, uint16_t value)
{
    dst[offset] = (uint8_t)(value & 0xffu);
    dst[offset + 1] = (uint8_t)(value >> 8);
}

struct JpgDest {
    uint8_t *dst;
    size_t cap;
    size_t len;
    bool overflow;
};

size_t jpg_dest_write(void *arg, size_t index, const void *data, size_t len)
{
    auto *out = static_cast<JpgDest *>(arg);
    if (!data || len == 0) return 0;
    if (index > out->cap || len > out->cap - index) {
        out->overflow = true;
        return len;
    }
    memcpy(out->dst + index, data, len);
    if (index + len > out->len) out->len = index + len;
    return len;
}

// 2x2 pixels at the stored box center. No outline. cx,cy is the same point
// kept in green_center / laser_center: origin + (size - 1) / 2.
void paint_center_dot(uint16_t *img, int cx, int cy, uint16_t color)
{
    for (int dy = 0; dy < 2; ++dy) {
        const int y = cy + dy;
        if (y < 0 || y >= (int)STREAM_HEIGHT) continue;
        for (int dx = 0; dx < 2; ++dx) {
            const int x = cx + dx;
            if (x < 0 || x >= (int)STREAM_WIDTH) continue;
            img[(size_t)y * STREAM_WIDTH + (size_t)x] = color;
        }
    }
}

size_t build_packet(uint8_t *dst, uint16_t *rgb565, int width,
                    const camera_detection_summary_t *summary,
                    const uint8_t *green_mask, const uint8_t *laser_mask,
                    int64_t *jpeg_us_out, int64_t *pack_us_out)
{
    if (jpeg_us_out) *jpeg_us_out = 0;
    if (pack_us_out) *pack_us_out = 0;
    if (!dst || !rgb565 || !summary || !green_mask || !laser_mask) return 0;
    const int64_t t_pack0 = esp_timer_get_time();
    memcpy(dst, "GLD1", 4);
    put_u16(dst, 4, STREAM_WIDTH);
    put_u16(dst, 6, STREAM_HEIGHT);
    uint16_t flags = (summary->green_found ? 1u : 0u) |
                     (summary->laser_found ? 2u : 0u) |
                     (summary->laser_height_cm > 0.0f ? 4u : 0u);
    put_u16(dst, 8, flags);
    put_u16(dst, 10, (uint16_t)summary->green_x);
    put_u16(dst, 12, (uint16_t)summary->green_y);
    put_u16(dst, 14, (uint16_t)summary->green_left);
    put_u16(dst, 16, (uint16_t)summary->green_top);
    put_u16(dst, 18, (uint16_t)summary->green_width);
    put_u16(dst, 20, (uint16_t)summary->green_height);
    put_u16(dst, 22, (uint16_t)summary->laser_x);
    put_u16(dst, 24, (uint16_t)summary->laser_y);
    put_u16(dst, 26, (uint16_t)summary->laser_left);
    put_u16(dst, 28, (uint16_t)summary->laser_top);
    put_u16(dst, 30, (uint16_t)summary->laser_width);
    put_u16(dst, 32, (uint16_t)summary->laser_height);
    put_u16(dst, 34, 0);
    const uint8_t green_count = summary->green_count < CAMERA_MAX_GREEN_BOXES
                                    ? summary->green_count
                                    : CAMERA_MAX_GREEN_BOXES;
    put_u16(dst, 36, green_count);
    for (uint8_t i = 0; i < green_count; ++i) {
        const size_t offset = 38 + (size_t)i * 8;
        put_u16(dst, offset, (uint16_t)summary->green_boxes[i].left);
        put_u16(dst, offset + 2, (uint16_t)summary->green_boxes[i].top);
        put_u16(dst, offset + 4, (uint16_t)summary->green_boxes[i].width);
        put_u16(dst, offset + 6, (uint16_t)summary->green_boxes[i].height);
    }
    // Masks were built on the detection task (incl. enclosed-highlight fill).
    // Paint center dots only on the JPEG source copy after masks are staged.
    uint8_t *mask_dst = dst + HEADER_BYTES + MAX_JPEG_BYTES;
    memcpy(mask_dst, green_mask, MASK_BYTES);
    memcpy(mask_dst + MASK_BYTES, laser_mask, MASK_BYTES);
    // Magenta on the green box, cyan on the laser box. RGB565 little-endian,
    // same layout the JPEG encoder reads.
    if (summary->green_found) {
        const uint8_t n = summary->green_count < CAMERA_MAX_GREEN_BOXES
                              ? summary->green_count : CAMERA_MAX_GREEN_BOXES;
        for (uint8_t i = 0; i < n; ++i) {
            const camera_detection_box_t &box = summary->green_boxes[i];
            if (box.width <= 0 || box.height <= 0) continue;
            paint_center_dot(rgb565, box.left + (box.width - 1) / 2,
                             box.top + (box.height - 1) / 2, 0xF81F);
        }
    }
    if (summary->laser_found && summary->laser_width > 0 && summary->laser_height > 0) {
        // laser_x/y is the tracked intensity-weighted centroid (smoothed).
        paint_center_dot(rgb565, summary->laser_x, summary->laser_y, 0x07FF);
    }
    // The sample is native little-endian RGB565 after the detector's byte swap.
    // 4:2:0 keeps full luma detail and drops enough chroma for the radio.
    const int64_t pack_before_jpeg_us = esp_timer_get_time() - t_pack0;
    jpgSetRgb565BE(false);
    jpgSetChroma(CHROMA_420);
    JpgDest jpg = {dst + HEADER_BYTES, MAX_JPEG_BYTES, 0, false};
    const int64_t t_jpeg0 = esp_timer_get_time();
    const bool ok = fmt2jpg_cb((uint8_t *)rgb565, (size_t)width * STREAM_HEIGHT * sizeof(uint16_t),
                               STREAM_WIDTH, STREAM_HEIGHT, PIXFORMAT_RGB565, JPEG_QUALITY,
                               jpg_dest_write, &jpg);
    const int64_t jpeg_us = esp_timer_get_time() - t_jpeg0;
    if (!ok || jpg.overflow || jpg.len < 2 || jpg.len > 0xffffu) return 0;
    const int64_t t_pack1 = esp_timer_get_time();
    put_u16(dst, 34, (uint16_t)jpg.len);
    memmove(dst + HEADER_BYTES + jpg.len, mask_dst, MASK_BYTES * 2);
    uint16_t height_mm = 0;
    if (summary->laser_found && summary->laser_height_cm > 0.0f) {
        const float mm = summary->laser_height_cm * 10.0f;
        if (mm < 65535.0f) height_mm = (uint16_t)(mm + 0.5f);
    }
    const size_t trailer = HEADER_BYTES + jpg.len + MASK_BYTES * 2;
    put_u16(dst, trailer, height_mm);
    uint8_t bright_v = 0, dark_v = 0, dark_p20 = 0, preview_tone = 0;
    uint16_t hot_permille = 0, sat_permille = 0, bloom = 0;
    greenlaser_ae_telemetry_ex(&bright_v, &dark_v, &dark_p20, &hot_permille,
                               &sat_permille, &bloom, &preview_tone);
    put_u16(dst, trailer + 2, (uint16_t)greenlaser_current_exposure());
    put_u16(dst, trailer + 4, bright_v);
    put_u16(dst, trailer + 6, dark_v);
    put_u16(dst, trailer + 8, hot_permille);
    dst[trailer + 10] = summary->laser_candidate_count;
    dst[trailer + 11] = summary->laser_track_state;
    dst[trailer + 12] = summary->laser_track_flags;
    dst[trailer + 13] = preview_tone;
    put_u16(dst, trailer + 14, summary->laser_dist_prev_q4);
    put_u16(dst, trailer + 16, sat_permille);
    dst[trailer + 18] = dark_p20;
    dst[trailer + 19] = 0;
    put_u16(dst, trailer + 20, bloom);
    const int64_t pack_us = pack_before_jpeg_us + (esp_timer_get_time() - t_pack1);
    if (jpeg_us_out) *jpeg_us_out = jpeg_us;
    if (pack_us_out) *pack_us_out = pack_us;
    return trailer + TRAILER_BYTES;
}

esp_err_t send_text(httpd_req_t *req, const char *type, const char *body)
{
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

esp_err_t index_handler(httpd_req_t *req)
{
    return send_text(req, "text/html; charset=utf-8", INDEX_HTML);
}

esp_err_t apple_captive_handler(httpd_req_t *req)
{
    static bool logged = false;
    if (!logged) {
        ESP_LOGI(TAG, "Captive-portal check %s", req->uri);
        logged = true;
    }
    return send_text(req, "text/html", APPLE_CAPTIVE_HTML);
}

esp_err_t plain_success_handler(httpd_req_t *req)
{
    return send_text(req, "text/plain", "success\n");
}

esp_err_t connect_test_handler(httpd_req_t *req)
{
    return send_text(req, "text/plain", "Microsoft Connect Test");
}

esp_err_t ncsi_handler(httpd_req_t *req)
{
    return send_text(req, "text/plain", "Microsoft NCSI");
}

esp_err_t no_content_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, nullptr, 0);
}

esp_err_t send_in_chunks(httpd_req_t *req, const uint8_t *data, size_t len,
                         uint8_t *scratch, size_t scratch_len)
{
    // Caller owns scratch for this request (per-server FrameTxCtx). Copied into
    // internal RAM one segment at a time — a single large send from PSRAM
    // historically dropped SoftAP clients.
    if (!scratch || scratch_len == 0) return ESP_ERR_INVALID_ARG;
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    // Required when the page on :80 fetches frames from :81 (different origin).
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    size_t offset = 0;
    while (offset < len) {
        size_t n = len - offset;
        if (n > scratch_len) n = scratch_len;
        memcpy(scratch, data + offset, n);
        if (httpd_resp_send_chunk(req, reinterpret_cast<const char *>(scratch), n) != ESP_OK) {
            return ESP_FAIL;
        }
        offset += n;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t frame_options_handler(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, nullptr, 0);
}

esp_err_t read_body(httpd_req_t *req, char *buf, size_t cap)
{
    if (!buf || cap < 2) return ESP_ERR_INVALID_ARG;
    const size_t total = req->content_len;
    if (total >= cap) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Body too large");
        return ESP_FAIL;
    }
    size_t got = 0;
    while (got < total) {
        const int n = httpd_req_recv(req, buf + got, total - got);
        if (n <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Body read failed");
            return ESP_FAIL;
        }
        got += (size_t)n;
    }
    buf[got] = 0;
    return ESP_OK;
}

bool json_get_bool(const char *json, const char *key, bool *out)
{
    if (!json || !key || !out) return false;
    char pattern[48];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (!p) return false;
    p = strchr(p + strlen(pattern), ':');
    if (!p) return false;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    if (!strncmp(p, "true", 4)) {
        *out = true;
        return true;
    }
    if (!strncmp(p, "false", 5)) {
        *out = false;
        return true;
    }
    return false;
}

bool json_get_motors(const char *json, uint16_t motors[FC_MOTOR_COUNT])
{
    if (!json || !motors) return false;
    const char *p = strstr(json, "\"motors\"");
    if (!p) return false;
    p = strchr(p, '[');
    if (!p) return false;
    ++p;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        while (*p == ' ' || *p == '\t' || *p == ',') ++p;
        char *end = nullptr;
        const long value = strtol(p, &end, 10);
        if (end == p) return false;
        if (value < FC_MOTOR_MIN || value > FC_MOTOR_MAX) return false;
        motors[i] = (uint16_t)value;
        p = end;
    }
    return true;
}

bool json_get_scales(const char *json, uint16_t scales[FC_MOTOR_COUNT])
{
    if (!json || !scales) return false;
    const char *p = strstr(json, "\"scales\"");
    if (!p) return false;
    p = strchr(p, '[');
    if (!p) return false;
    ++p;
    for (int i = 0; i < FC_MOTOR_COUNT; ++i) {
        while (*p == ' ' || *p == '\t' || *p == ',') ++p;
        char *end = nullptr;
        const long value = strtol(p, &end, 10);
        if (end == p) return false;
        if (value < FC_MOTOR_SCALE_MIN || value > FC_MOTOR_SCALE_MAX) return false;
        scales[i] = (uint16_t)value;
        p = end;
    }
    return true;
}

bool json_get_int(const char *json, const char *key, long *out)
{
    if (!json || !key || !out) return false;
    char pattern[48];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(json, pattern);
    if (!p) return false;
    p = strchr(p + strlen(pattern), ':');
    if (!p) return false;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    char *end = nullptr;
    const long value = strtol(p, &end, 10);
    if (end == p) return false;
    *out = value;
    return true;
}

// Escape a short status string into a JSON string body (no surrounding quotes).
void json_escape_str(const char *in, char *out, size_t out_cap)
{
    if (!out || out_cap == 0) return;
    size_t o = 0;
    if (!in) {
        out[0] = '\0';
        return;
    }
    for (size_t i = 0; in[i] != '\0' && o + 2 < out_cap; ++i) {
        const unsigned char c = (unsigned char)in[i];
        if (c == '"' || c == '\\') {
            if (o + 3 >= out_cap) break;
            out[o++] = '\\';
            out[o++] = (char)c;
        } else if (c < 0x20) {
            // drop control chars (keep JSON valid)
            continue;
        } else {
            out[o++] = (char)c;
        }
    }
    out[o] = '\0';
}

esp_err_t send_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

esp_err_t fc_status_handler(httpd_req_t *req)
{
    fc_command_status_t st = {};
    fc_command_centre_get_status(&st);
    uint16_t master = st.motors[0];
    for (int i = 1; i < FC_MOTOR_COUNT; ++i) {
        if (st.motors[i] < master) master = st.motors[i];
    }
    fc_mav_esc_telem_diag_t ed = {};
    fc_mavlink_get_esc_telem_diag(&ed);
    auto_flight_status_t ast = {};
    auto_flight_get_status(&ast);
    char status_esc[192];
    char auto_status_esc[160];
    char mode_esc[32];
    json_escape_str(st.status_text, status_esc, sizeof(status_esc));
    json_escape_str(ast.status, auto_status_esc, sizeof(auto_status_esc));
    json_escape_str(st.flight_mode[0] ? st.flight_mode : "-", mode_esc, sizeof(mode_esc));
    char json[3200];
    const int n = snprintf(
             json, sizeof(json),
             "{\"uart_ready\":%s,\"fc_connected\":%s,\"fc_armed\":%s,"
             "\"motor_test_enabled\":%s,\"flight_enabled\":%s,\"auto_enabled\":%s,"
             "\"msp_arming_allowed\":%s,\"motors_allowed\":%s,"
             "\"fc_variant\":\"%s\",\"flight_mode\":\"%s\",\"status\":\"%s\","
             "\"uart_tx\":%d,\"uart_rx\":%d,"
             "\"throttle_pct\":%u,\"rc_thr_pwm\":%u,"
             "\"roll_deg\":%.2f,\"pitch_deg\":%.2f,\"yaw_deg\":%.2f,"
             "\"master\":%u,\"motors\":[%u,%u,%u,%u],"
             "\"motors_sent\":[%u,%u,%u,%u],"
             "\"motor_scale\":[%u,%u,%u,%u],"
             "\"esc_telem_valid\":%s,\"esc_rpm\":[%u,%u,%u,%u],"
             "\"esc_count\":[%u,%u,%u,%u],"
             "\"esc_diag\":{\"frames\":%u,\"ok\":%u,\"short\":%u,\"crc_fail\":%u,"
             "\"expire\":%u,\"last_len\":%u,\"last_rx_ms\":%u,"
             "\"last_rpm\":[%u,%u,%u,%u],\"last_count\":[%u,%u,%u,%u]},"
             "\"motor_out\":[%u,%u,%u,%u],"
             "\"auto\":{\"state\":%d,\"state_name\":\"%s\",\"owner_name\":\"%s\","
             "\"session_active\":%s,\"emergency_latched\":%s,"
             "\"link_loss_latched\":%s,\"fc_mode_stabilize\":%s,"
             "\"visual_enabled\":%s,\"laser_trusted\":%s,\"green_trusted\":%s,"
             "\"tracking_ready\":%s,\"pilot_connected\":%s,\"sticks_neutral\":%s,\"pilot_thr_pct\":%u,"
             "\"height_cm\":%.2f,\"thr_pct_cmd\":%.1f,"
             "\"roll_cmd_deg\":%.2f,\"pitch_cmd_deg\":%.2f,"
             "\"status\":\"%s\"}}",
             st.uart_ready ? "true" : "false",
             st.fc_connected ? "true" : "false",
             st.fc_armed ? "true" : "false",
             st.motor_test_enabled ? "true" : "false",
             st.flight_enabled ? "true" : "false",
             st.auto_enabled ? "true" : "false",
             st.msp_arming_allowed ? "true" : "false",
             st.motors_allowed ? "true" : "false",
             st.fc_variant[0] ? st.fc_variant : "",
             mode_esc,
             status_esc,
             FC_UART_TX_GPIO, FC_UART_RX_GPIO,
             (unsigned)st.throttle_pct,
             (unsigned)st.rc_thr_pwm,
             (double)st.roll_deg, (double)st.pitch_deg, (double)st.yaw_deg,
             (unsigned)master,
             (unsigned)st.motors[0], (unsigned)st.motors[1],
             (unsigned)st.motors[2], (unsigned)st.motors[3],
             (unsigned)st.motors_sent[0], (unsigned)st.motors_sent[1],
             (unsigned)st.motors_sent[2], (unsigned)st.motors_sent[3],
             (unsigned)st.motor_scale[0], (unsigned)st.motor_scale[1],
             (unsigned)st.motor_scale[2], (unsigned)st.motor_scale[3],
             st.esc_telem_valid ? "true" : "false",
             (unsigned)st.esc_rpm[0], (unsigned)st.esc_rpm[1],
             (unsigned)st.esc_rpm[2], (unsigned)st.esc_rpm[3],
             (unsigned)st.esc_count[0], (unsigned)st.esc_count[1],
             (unsigned)st.esc_count[2], (unsigned)st.esc_count[3],
             (unsigned)ed.rx_frames, (unsigned)ed.rx_accepted,
             (unsigned)ed.rx_short, (unsigned)ed.rx_crc_fail,
             (unsigned)ed.expire_count, (unsigned)ed.last_payload_len,
             (unsigned)ed.last_rx_ms,
             (unsigned)ed.last_rpm[0], (unsigned)ed.last_rpm[1],
             (unsigned)ed.last_rpm[2], (unsigned)ed.last_rpm[3],
             (unsigned)ed.last_count[0], (unsigned)ed.last_count[1],
             (unsigned)ed.last_count[2], (unsigned)ed.last_count[3],
             (unsigned)st.motor_out[0], (unsigned)st.motor_out[1],
             (unsigned)st.motor_out[2], (unsigned)st.motor_out[3],
             (int)ast.state, auto_flight_state_name(ast.state),
             auto_flight_owner_name(ast.owner),
             ast.session_active ? "true" : "false",
             ast.emergency_latched ? "true" : "false",
             ast.link_loss_latched ? "true" : "false",
             ast.fc_mode_stabilize ? "true" : "false",
             ast.visual_enabled ? "true" : "false",
             ast.laser_trusted ? "true" : "false",
             ast.green_trusted ? "true" : "false",
             ast.tracking_ready ? "true" : "false",
             ast.pilot_connected ? "true" : "false",
             ast.sticks_neutral ? "true" : "false",
             (unsigned)ast.pilot_thr_pct,
             (double)(isfinite(ast.height_cm) ? ast.height_cm : -1.0),
             (double)ast.thr_pct_cmd,
             (double)ast.roll_cmd_deg, (double)ast.pitch_cmd_deg,
             auto_status_esc);
    if (n < 0 || n >= (int)sizeof(json)) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return send_json(req, "{\"ok\":false,\"error\":\"status JSON overflow\"}");
    }
    return send_json(req, json);
}

esp_err_t fc_motor_test_handler(httpd_req_t *req)
{
    char body[128];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    bool enable = false;
    if (!json_get_bool(body, "enable", &enable)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return send_json(req, "{\"ok\":false,\"error\":\"enable bool required\"}");
    }
    if (!fc_command_centre_set_motor_test(enable)) {
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req, "{\"ok\":false,\"error\":\"FC offline or MSP authorize failed\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_motors_handler(httpd_req_t *req)
{
    char body[160];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    uint16_t motors[FC_MOTOR_COUNT] = {
        FC_MOTOR_MIN, FC_MOTOR_MIN, FC_MOTOR_MIN, FC_MOTOR_MIN};
    if (!json_get_motors(body, motors)) {
        return send_json(req, "{\"ok\":false,\"error\":\"motors[4] 1000-2000 required\"}");
    }
    if (!fc_command_centre_set_motors(motors)) {
        return send_json(req, "{\"ok\":false,\"error\":\"Motor test not enabled\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_motor_scales_handler(httpd_req_t *req)
{
    char body[160];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    uint16_t scales[FC_MOTOR_COUNT] = {
        FC_MOTOR_SCALE_UNITY, FC_MOTOR_SCALE_UNITY,
        FC_MOTOR_SCALE_UNITY, FC_MOTOR_SCALE_UNITY};
    if (!json_get_scales(body, scales)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return send_json(req, "{\"ok\":false,\"error\":\"scales[4] 500-1500 required\"}");
    }
    if (!fc_command_centre_set_motor_scales(scales)) {
        return send_json(req, "{\"ok\":false,\"error\":\"Could not set motor scales\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_stop_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    fc_command_centre_stop_motors();
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_disarm_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    const bool ok = fc_command_centre_disarm();
    return send_json(req, ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"Disarm failed\"}");
}

esp_err_t fc_flight_handler(httpd_req_t *req)
{
    char body[128];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    bool enable = false;
    if (!json_get_bool(body, "enable", &enable)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return send_json(req, "{\"ok\":false,\"error\":\"enable bool required\"}");
    }
    if (!fc_command_centre_set_flight(enable)) {
        httpd_resp_set_status(req, "409 Conflict");
        if (!enable) {
            return send_json(req,
                "{\"ok\":false,\"error\":\"FORCE DISARM failed (no/rejected ACK) — "
                "RC thr stopped; check FC ARM — motors may still be running\"}");
        }
        return send_json(req, "{\"ok\":false,\"error\":\"Flight authorize failed (link/mode/motor-test/auto)\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_status_handler(httpd_req_t *req)
{
    auto_flight_status_t st = {};
    auto_flight_get_status(&st);
    char json[1024];
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"state\":%d,\"state_name\":\"%s\",\"owner_name\":\"%s\","
             "\"session_active\":%s,\"emergency_latched\":%s,"
             "\"link_loss_latched\":%s,\"fc_mode_stabilize\":%s,"
             "\"visual_enabled\":%s,\"laser_trusted\":%s,\"green_trusted\":%s,"
             "\"tracking_ready\":%s,\"pilot_connected\":%s,\"sticks_neutral\":%s,"
             "\"landed_state_available\":%s,\"landed_state\":%u,"
             "\"state_ms\":%u,\"exposure_ms_left\":%u,\"recovery_ms_left\":%u,"
             "\"height_cm\":%.2f,\"error_x_px\":%.2f,\"error_y_px\":%.2f,"
             "\"roll_cmd_deg\":%.2f,\"pitch_cmd_deg\":%.2f,"
             "\"thr_pct_cmd\":%.1f,\"hover_thr_pct\":%.1f,"
             "\"pilot_roll_pwm\":%u,\"pilot_pitch_pwm\":%u,"
             "\"pilot_yaw_pwm\":%u,\"pilot_thr_pct\":%u,"
             "\"status\":\"%s\"}",
             (int)st.state, auto_flight_state_name(st.state),
             auto_flight_owner_name(st.owner),
             st.session_active ? "true" : "false",
             st.emergency_latched ? "true" : "false",
             st.link_loss_latched ? "true" : "false",
             st.fc_mode_stabilize ? "true" : "false",
             st.visual_enabled ? "true" : "false",
             st.laser_trusted ? "true" : "false",
             st.green_trusted ? "true" : "false",
             st.tracking_ready ? "true" : "false",
             st.pilot_connected ? "true" : "false",
             st.sticks_neutral ? "true" : "false",
             st.landed_state_available ? "true" : "false",
             (unsigned)st.landed_state,
             (unsigned)st.state_ms, (unsigned)st.exposure_ms_left,
             (unsigned)st.recovery_ms_left,
             (double)(isfinite(st.height_cm) ? st.height_cm : -1.0),
             (double)st.error_x_px, (double)st.error_y_px,
             (double)st.roll_cmd_deg, (double)st.pitch_cmd_deg,
             (double)st.thr_pct_cmd, (double)st.hover_thr_pct,
             (unsigned)st.pilot_roll_pwm, (unsigned)st.pilot_pitch_pwm,
             (unsigned)st.pilot_yaw_pwm, (unsigned)st.pilot_thr_pct,
             st.status[0] ? st.status : "");
    return send_json(req, json);
}

esp_err_t auto_pilot_handler(httpd_req_t *req)
{
    char body[192];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    bool connected = false;
    long roll = FC_RC_PWM_TRIM, pitch = FC_RC_PWM_TRIM, yaw = FC_RC_PWM_TRIM, thr_pct = 0;
    (void)json_get_bool(body, "connected", &connected);
    if (!json_get_int(body, "roll_pwm", &roll)) (void)json_get_int(body, "roll", &roll);
    if (!json_get_int(body, "pitch_pwm", &pitch)) (void)json_get_int(body, "pitch", &pitch);
    if (!json_get_int(body, "yaw_pwm", &yaw)) (void)json_get_int(body, "yaw", &yaw);
    (void)json_get_int(body, "thr_pct", &thr_pct);
    if (roll < FC_RC_PWM_MIN) roll = FC_RC_PWM_MIN;
    if (roll > FC_RC_PWM_MAX) roll = FC_RC_PWM_MAX;
    if (pitch < FC_RC_PWM_MIN) pitch = FC_RC_PWM_MIN;
    if (pitch > FC_RC_PWM_MAX) pitch = FC_RC_PWM_MAX;
    if (yaw < FC_RC_PWM_MIN) yaw = FC_RC_PWM_MIN;
    if (yaw > FC_RC_PWM_MAX) yaw = FC_RC_PWM_MAX;
    if (thr_pct < 0) thr_pct = 0;
    if (thr_pct > FC_THR_PERMILLE_MAX) thr_pct = FC_THR_PERMILLE_MAX;
    char err[128] = {};
    if (!auto_flight_set_pilot_input(connected, (uint16_t)roll, (uint16_t)pitch,
                                     (uint16_t)yaw, (uint16_t)thr_pct, err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        char json[200];
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}",
                 err[0] ? err : "pilot input rejected");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_pilot_takeover_handler(httpd_req_t *req)
{
    char body[16];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    char err[128] = {};
    if (!auto_flight_pilot_takeover(err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        char json[200];
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}",
                 err[0] ? err : "pilot takeover rejected");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_pilot_arm_handler(httpd_req_t *req)
{
    char body[16];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;

    auto_flight_status_t pilot = {};
    fc_command_status_t fc = {};
    auto_flight_get_status(&pilot);
    fc_command_centre_get_status(&fc);
    if (!fc.fc_connected || !pilot.session_active ||
        pilot.state != AUTO_STATE_PILOT_MANUAL || pilot.owner != AUTO_OWNER_PILOT ||
        !pilot.fc_mode_stabilize || !pilot.pilot_connected ||
        !pilot.sticks_neutral || pilot.pilot_thr_pct > 50 ||
        pilot.emergency_latched || pilot.link_loss_latched ||
        fc.motor_test_enabled || fc.flight_enabled || fc.fc_armed) {
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req, "{\"ok\":false,\"error\":\"Arm blocked: require connected FC, PILOT control in STABILIZE, neutral sticks, throttle <=5%, and disarmed state\"}");
    }
    if (!fc_command_centre_arm(true)) {
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req, "{\"ok\":false,\"error\":\"FC rejected arm request; check FC status and PreArm messages\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_start_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    char err[128] = {};
    if (!auto_flight_start(err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        char json[200];
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}",
                 err[0] ? err : "start failed");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_land_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    char err[128] = {};
    if (!auto_flight_land(err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        char json[200];
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}",
                 err[0] ? err : "land failed");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t auto_emergency_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    char err[128] = {};
    if (!auto_flight_emergency_stop(err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req,
            "{\"ok\":false,\"error\":\"Emergency force-disarm send failed — check FC ARM\"}");
    }
    return send_json(req, "{\"ok\":true,\"latched\":true}");
}

esp_err_t auto_clear_latch_handler(httpd_req_t *req)
{
    char body[64];
    if (req->content_len > 0 && read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    char err[128] = {};
    if (!auto_flight_clear_emergency_latch(err, sizeof(err))) {
        httpd_resp_set_status(req, "409 Conflict");
        char json[200];
        snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}",
                 err[0] ? err : "clear failed");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_throttle_handler(httpd_req_t *req)
{
    char body[128];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    long pct = 0;
    if (!json_get_int(body, "pct", &pct) || pct < 0 || pct > 1000) {
        httpd_resp_set_status(req, "400 Bad Request");
        return send_json(req, "{\"ok\":false,\"error\":\"pct 0-1000 (0.1% units) required\"}");
    }
    if (!fc_command_centre_set_throttle((uint16_t)pct)) {
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req, "{\"ok\":false,\"error\":\"Throttle rejected (arm/flight required)\"}");
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t fc_arm_handler(httpd_req_t *req)
{
    char body[128];
    if (read_body(req, body, sizeof(body)) != ESP_OK) return ESP_FAIL;
    bool arm = false;
    if (!json_get_bool(body, "arm", &arm)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return send_json(req, "{\"ok\":false,\"error\":\"arm bool required\"}");
    }
    if (!fc_command_centre_arm(arm)) {
        fc_command_status_t st = {};
        fc_command_centre_get_status(&st);
        char json[220];
        snprintf(json, sizeof(json),
                 "{\"ok\":false,\"error\":\"%s\"}",
                 st.status_text[0] ? st.status_text
                                   : "Arm/disarm rejected — check PreArm on FC");
        httpd_resp_set_status(req, "409 Conflict");
        return send_json(req, json);
    }
    return send_json(req, "{\"ok\":true}");
}

esp_err_t frame_handler(httpd_req_t *req)
{
    // A recent viewer is what starts preview encoding. Recording it before
    // the wait lets the next camera frame begin compressing immediately.
    last_view_us = esp_timer_get_time();
    // Per-server TX context from URI user_ctx (port 80 → ctx0, port 81 → ctx1).
    auto *ctx = static_cast<FrameTxCtx *>(req->user_ctx);
    if (!ctx) ctx = &frame_tx_ctx[0];
    if (!frame_mutex || !ctx->ready || !published_packet || !ctx->packet) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Frame buffer unavailable");
        return ESP_FAIL;
    }
    // Block until a frame newer than the last response is ready. Sending the
    // same JPEG again just fills the radio and drags the display rate down.
    if (xSemaphoreTake(ctx->ready, pdMS_TO_TICKS(800)) != pdTRUE) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_hdr(req, "Retry-After", "1");
        return httpd_resp_send(req, "Camera is starting", HTTPD_RESP_USE_STRLEN);
    }
    if (xSemaphoreTake(frame_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_hdr(req, "Retry-After", "1");
        return httpd_resp_send(req, "Camera is busy", HTTPD_RESP_USE_STRLEN);
    }
    if (!frame_available) {
        xSemaphoreGive(frame_mutex);
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_hdr(req, "Retry-After", "1");
        return httpd_resp_send(req, "Camera is starting", HTTPD_RESP_USE_STRLEN);
    }
    // Snapshot under the mutex, then release before the slow chunked send so
    // JPEG publish and the other server's /frame are not blocked on Wi-Fi.
    memcpy(ctx->packet, published_packet, published_bytes);
    const size_t send_bytes = published_bytes;
    xSemaphoreGive(frame_mutex);

    const esp_err_t send_err =
        send_in_chunks(req, ctx->packet, send_bytes, ctx->scratch, sizeof(ctx->scratch));
    if (send_err == ESP_OK) {
        __atomic_fetch_add(&diag_http_ok, 1u, __ATOMIC_RELAXED);
    }
    return send_err;
}

int dns_question_end(const uint8_t *buf, int len)
{
    if (len < 12) return -1;
    const int questions = (buf[4] << 8) | buf[5];
    if (questions != 1) return -1;
    int offset = 12;
    for (int hops = 0; hops < 32 && offset < len; ++hops) {
        const uint8_t label = buf[offset];
        if (label == 0) {
            offset += 1;
            return (offset + 4 <= len) ? offset + 4 : -1;
        }
        if ((label & 0xC0) == 0xC0) {
            offset += 2;
            return (offset + 4 <= len) ? offset + 4 : -1;
        }
        if ((label & 0xC0) != 0 || offset + 1 + label >= len) return -1;
        offset += 1 + label;
    }
    return -1;
}

void dns_server_task(void *)
{
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "DNS socket failed");
        vTaskDelete(nullptr);
        return;
    }
    int reuse = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(53);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    while (bind(sock, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        ESP_LOGW(TAG, "DNS bind failed, retrying");
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGI(TAG, "DNS server answering every name with 192.168.4.1");

    uint8_t rx[512];
    uint8_t tx[512];
    bool logged = false;
    while (true) {
        sockaddr_in from = {};
        socklen_t from_len = sizeof(from);
        const int len = recvfrom(sock, rx, sizeof(rx), 0,
                                 reinterpret_cast<sockaddr *>(&from), &from_len);
        if (len < 12 || (rx[2] & 0x80) != 0) continue;
        const int end = dns_question_end(rx, len);
        if (end < 0 || end + 16 > (int)sizeof(tx)) continue;
        memcpy(tx, rx, end);
        tx[2] = 0x81;
        tx[3] = 0x80;
        tx[6] = 0;
        tx[7] = 0;
        tx[8] = tx[9] = 0;
        tx[10] = tx[11] = 0;
        int reply_len = end;
        const int qtype = (tx[end - 4] << 8) | tx[end - 3];
        const int qclass = (tx[end - 2] << 8) | tx[end - 1];
        if (qtype == 1 && qclass == 1) {
            tx[7] = 1;
            uint8_t *answer = tx + end;
            answer[0] = 0xC0;
            answer[1] = 0x0C;
            answer[2] = 0x00;
            answer[3] = 0x01;
            answer[4] = 0x00;
            answer[5] = 0x01;
            answer[6] = 0x00;
            answer[7] = 0x00;
            answer[8] = 0x00;
            answer[9] = 60;
            answer[10] = 0x00;
            answer[11] = 4;
            answer[12] = 192;
            answer[13] = 168;
            answer[14] = 4;
            answer[15] = 1;
            reply_len = end + 16;
        }
        sendto(sock, tx, reply_len, 0, reinterpret_cast<sockaddr *>(&from), from_len);
        if (!logged) {
            ESP_LOGI(TAG, "Answered first DNS query");
            logged = true;
        }
    }
}

// Compresses a preview slot on core 0. Masks are already filled on core 1;
// a synchronous encode+mask path was ~70 ms and pulled the pipeline down.
uint32_t preview_nonzero(const uint16_t *pixels, int y0, int y1)
{
    uint32_t count = 0;
    if (!pixels) return 0;
    for (int y = y0; y < y1; y += 2) {
        const uint16_t *row = pixels + (size_t)y * STREAM_WIDTH;
        for (int x = 0; x < (int)STREAM_WIDTH; x += 4) {
            if (row[x] != 0) ++count;
        }
    }
    return count;
}

void jpeg_preview_task(void *)
{
    uint32_t encoded = 0;
    int64_t encode_total_us = 0;
    int64_t wait_sum_us = 0, jpeg_sum_us = 0, pack_sum_us = 0, total_sum_us = 0;
    int64_t wait_min = INT64_MAX, jpeg_min = INT64_MAX, pack_min = INT64_MAX, total_min = INT64_MAX;
    int64_t wait_max = 0, jpeg_max = 0, pack_max = 0, total_max = 0;
    uint32_t profile_n = 0;
    size_t last_jpeg_bytes = 0;
    int64_t wait_t0 = esp_timer_get_time();
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const int64_t wait_us = esp_timer_get_time() - wait_t0;
        const int slot = __atomic_load_n(&preview_ready_slot, __ATOMIC_ACQUIRE);
        if (slot < 0 || slot > 1 || !packet_bufs[0] || !packet_bufs[1]) {
            __atomic_store_n(&encode_busy, 0, __ATOMIC_RELEASE);
            wait_t0 = esp_timer_get_time();
            continue;
        }
        PreviewSlot &ps = preview_slots[slot];
        // Drop any stale cached lines, then encode JPEG only (masks already ready).
        esp_cache_msync(ps.pixels, PREVIEW_BYTES,
                        ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        esp_cache_msync(ps.green_mask, MASK_BYTES,
                        ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        esp_cache_msync(ps.laser_mask, MASK_BYTES,
                        ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);

        // Preview-only shadow lift on the JPEG source copy. sampled_frame /
        // detection path never sees this buffer after publish memcpy.
#if PREVIEW_TONE_ENABLE
        ensure_preview_tone_lut();
        tone_lut_apply_rgb565(ps.pixels, STREAM_WIDTH * STREAM_HEIGHT,
                              g_preview_tone_lut);
#endif

        uint8_t *build = packet_bufs[packet_build_idx & 1];
        int64_t jpeg_us = 0, pack_us = 0;
        const int64_t start_us = esp_timer_get_time();
        const size_t packet_bytes = build_packet(build, ps.pixels, (int)STREAM_WIDTH,
                                                  &ps.summary, ps.green_mask, ps.laser_mask,
                                                  &jpeg_us, &pack_us);
        const int64_t elapsed_us = esp_timer_get_time() - start_us;
        encode_total_us += elapsed_us;
        wait_sum_us += wait_us;
        jpeg_sum_us += jpeg_us;
        pack_sum_us += pack_us;
        total_sum_us += elapsed_us;
        if (wait_us < wait_min) wait_min = wait_us;
        if (wait_us > wait_max) wait_max = wait_us;
        if (jpeg_us < jpeg_min) jpeg_min = jpeg_us;
        if (jpeg_us > jpeg_max) jpeg_max = jpeg_us;
        if (pack_us < pack_min) pack_min = pack_us;
        if (pack_us > pack_max) pack_max = pack_us;
        if (elapsed_us < total_min) total_min = elapsed_us;
        if (elapsed_us > total_max) total_max = elapsed_us;
        ++profile_n;
        if (packet_bytes && frame_mutex &&
            xSemaphoreTake(frame_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            // Pointer swap avoids memcpy of the finished packet into published.
            published_packet = build;
            published_bytes = packet_bytes;
            packet_build_idx ^= 1;
            frame_available = true;
            last_jpeg_bytes = packet_bytes - HEADER_BYTES - MASK_BYTES * 2 - TRAILER_BYTES;
            xSemaphoreGive(frame_mutex);
            __atomic_fetch_add(&diag_jpeg_ok, 1u, __ATOMIC_RELAXED);
            // Wake each server independently; binary coalesce = latest frame only.
            if (frame_ready_80) xSemaphoreGive(frame_ready_80);
            if (video_server_ok && frame_ready_81) xSemaphoreGive(frame_ready_81);
        }
        __atomic_store_n(&encode_busy, 0, __ATOMIC_RELEASE);
        if (packet_bytes && (++encoded <= 2 || encoded % 30 == 0)) {
            ESP_LOGI(TAG, "Preview JPEG %u bytes, encode %.1f ms, pixels top/mid/bot %u/%u/%u",
                     (unsigned)last_jpeg_bytes,
                     encoded < 30 ? (float)elapsed_us / 1000.0f
                                  : (float)encode_total_us / 30.0f / 1000.0f,
                     (unsigned)preview_nonzero(ps.pixels, 0, 50),
                     (unsigned)preview_nonzero(ps.pixels, 50, 100),
                     (unsigned)preview_nonzero(ps.pixels, 100, (int)STREAM_HEIGHT));
            if (encoded % 30 == 0) encode_total_us = 0;
        }
        if (profile_n >= 30) {
            ESP_LOGI(TAG,
                     "JPEG stages ms avg/min/max over %u: wait %.1f/%.1f/%.1f "
                     "jpeg %.1f/%.1f/%.1f pack %.1f/%.1f/%.1f build_total %.1f/%.1f/%.1f",
                     (unsigned)profile_n,
                     (float)wait_sum_us / profile_n / 1000.0f,
                     wait_min == INT64_MAX ? 0.0f : (float)wait_min / 1000.0f,
                     (float)wait_max / 1000.0f,
                     (float)jpeg_sum_us / profile_n / 1000.0f,
                     jpeg_min == INT64_MAX ? 0.0f : (float)jpeg_min / 1000.0f,
                     (float)jpeg_max / 1000.0f,
                     (float)pack_sum_us / profile_n / 1000.0f,
                     pack_min == INT64_MAX ? 0.0f : (float)pack_min / 1000.0f,
                     (float)pack_max / 1000.0f,
                     (float)total_sum_us / profile_n / 1000.0f,
                     total_min == INT64_MAX ? 0.0f : (float)total_min / 1000.0f,
                     (float)total_max / 1000.0f);
            profile_n = 0;
            wait_sum_us = jpeg_sum_us = pack_sum_us = total_sum_us = 0;
            wait_min = jpeg_min = pack_min = total_min = INT64_MAX;
            wait_max = jpeg_max = pack_max = total_max = 0;
        }
        wait_t0 = esp_timer_get_time();
    }
}
} // namespace

extern "C" bool web_server_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Network interface init failed: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Event loop init failed: %s", esp_err_to_name(err));
        return false;
    }
    if (!esp_netif_create_default_wifi_ap()) {
        ESP_LOGE(TAG, "Could not create access point interface");
        return false;
    }

    wifi_init_config_t wifi_init = WIFI_INIT_CONFIG_DEFAULT();
    if ((err = esp_wifi_init(&wifi_init)) != ESP_OK) return false;
    wifi_config_t ap = {};
    memcpy(ap.ap.ssid, AP_SSID, sizeof(AP_SSID) - 1);
    memcpy(ap.ap.password, AP_PASSWORD, sizeof(AP_PASSWORD) - 1);
    ap.ap.ssid_len = sizeof(AP_SSID) - 1;
    ap.ap.channel = 6;
    ap.ap.max_connection = 2;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    // Optional protected management frames. macOS associates, then drops
    // softAPs that do not advertise this once traffic starts.
    ap.ap.pmf_cfg.capable = true;
    ap.ap.pmf_cfg.required = false;
    if ((err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                           wifi_event_log, nullptr)) != ESP_OK ||
        (err = esp_wifi_set_mode(WIFI_MODE_AP)) != ESP_OK ||
        (err = esp_wifi_set_config(WIFI_IF_AP, &ap)) != ESP_OK ||
        (err = esp_wifi_set_ps(WIFI_PS_NONE)) != ESP_OK ||
        (err = esp_wifi_start()) != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi AP start failed: %s", esp_err_to_name(err));
        return false;
    }
    // Leave transmit power at the ESP-IDF default. The prior 11 dBm cap
    // weakened association and caused clients to drop at ordinary distances.

    frame_mutex = xSemaphoreCreateMutex();
    frame_ready_80 = xSemaphoreCreateBinary();
    frame_ready_81 = xSemaphoreCreateBinary();
    packet_bufs[0] = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    packet_bufs[1] = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    frame_tx_ctx[0].packet = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    frame_tx_ctx[1].packet = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    frame_tx_ctx[0].ready = frame_ready_80;
    frame_tx_ctx[1].ready = frame_ready_81;
    published_packet = nullptr;
    published_bytes = 0;
    packet_build_idx = 0;
    preview_ready_slot = 0;
    video_server = nullptr;
    video_server_ok = false;
    for (int i = 0; i < 2; ++i) {
        preview_slots[i].pixels = (uint16_t *)heap_caps_aligned_alloc(
            64, PREVIEW_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        preview_slots[i].green_mask = (uint8_t *)heap_caps_malloc(
            MASK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        preview_slots[i].laser_mask = (uint8_t *)heap_caps_malloc(
            MASK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        preview_slots[i].summary = {};
    }
    if (!frame_mutex || !frame_ready_80 || !frame_ready_81 ||
        !packet_bufs[0] || !packet_bufs[1] ||
        !frame_tx_ctx[0].packet || !frame_tx_ctx[1].packet ||
        !preview_slots[0].pixels || !preview_slots[1].pixels ||
        !preview_slots[0].green_mask || !preview_slots[1].green_mask ||
        !preview_slots[0].laser_mask || !preview_slots[1].laser_mask) {
        ESP_LOGE(TAG, "Could not allocate live-view buffers");
        return false;
    }
    // Below the HTTP server so a finished frame is sent before the next
    // encode, and below capture/Wi-Fi so the radio keeps the Mac associated.
    if (xTaskCreatePinnedToCore(jpeg_preview_task, "jpeg_preview", 8192,
                                nullptr, 2, &jpeg_task_handle, 0) != pdPASS) {
        ESP_LOGE(TAG, "Preview encoder task failed");
        return false;
    }

    // Port 80: UI + FC APIs. Port 81: video only (same SoftAP IP).
    // Socket budget (with CONFIG_LWIP_MAX_SOCKETS raised): each httpd uses
    // ~2 overhead sockets + max_open_sockets; DNS uses 1.
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32768;
    config.stack_size = 10240;
    config.max_uri_handlers = 36;
    // Was 3: browser poll (/api/fc/status) + video fallback + captive probes
    // exhausted sockets → fetch NetworkError → UI "Link: error".
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    // Keep HTTP transfer work off core 1, which runs the detector.
    config.core_id = 0;
    config.task_priority = 3;
    if ((err = httpd_start(&server, &config)) != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server start failed: %s", esp_err_to_name(err));
        return false;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = nullptr},
        // Fallback video endpoint on :80 if :81 fails to start or is blocked.
        {.uri = "/frame", .method = HTTP_GET, .handler = frame_handler, .user_ctx = &frame_tx_ctx[0]},
        {.uri = "/frame", .method = HTTP_OPTIONS, .handler = frame_options_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/status", .method = HTTP_GET, .handler = fc_status_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motor-test", .method = HTTP_POST, .handler = fc_motor_test_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motors", .method = HTTP_POST, .handler = fc_motors_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motor-scales", .method = HTTP_POST, .handler = fc_motor_scales_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/stop", .method = HTTP_POST, .handler = fc_stop_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/disarm", .method = HTTP_POST, .handler = fc_disarm_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/flight", .method = HTTP_POST, .handler = fc_flight_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/throttle", .method = HTTP_POST, .handler = fc_throttle_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/arm", .method = HTTP_POST, .handler = fc_arm_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/status", .method = HTTP_GET, .handler = auto_status_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/pilot", .method = HTTP_POST, .handler = auto_pilot_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/pilot-takeover", .method = HTTP_POST, .handler = auto_pilot_takeover_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/pilot-arm", .method = HTTP_POST, .handler = auto_pilot_arm_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/start", .method = HTTP_POST, .handler = auto_start_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/land", .method = HTTP_POST, .handler = auto_land_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/emergency-stop", .method = HTTP_POST, .handler = auto_emergency_handler, .user_ctx = nullptr},
        {.uri = "/api/auto/clear-latch", .method = HTTP_POST, .handler = auto_clear_latch_handler, .user_ctx = nullptr},
        {.uri = "/hotspot-detect.html", .method = HTTP_GET, .handler = apple_captive_handler, .user_ctx = nullptr},
        {.uri = "/hotspotdetect.html", .method = HTTP_GET, .handler = apple_captive_handler, .user_ctx = nullptr},
        {.uri = "/library/test/success.html", .method = HTTP_GET, .handler = apple_captive_handler, .user_ctx = nullptr},
        {.uri = "/generate_204", .method = HTTP_GET, .handler = no_content_handler, .user_ctx = nullptr},
        {.uri = "/gen_204", .method = HTTP_GET, .handler = no_content_handler, .user_ctx = nullptr},
        {.uri = "/connecttest.txt", .method = HTTP_GET, .handler = connect_test_handler, .user_ctx = nullptr},
        {.uri = "/ncsi.txt", .method = HTTP_GET, .handler = ncsi_handler, .user_ctx = nullptr},
        {.uri = "/success.txt", .method = HTTP_GET, .handler = plain_success_handler, .user_ctx = nullptr},
        {.uri = "/canonical.html", .method = HTTP_GET, .handler = plain_success_handler, .user_ctx = nullptr},
    };
    for (const httpd_uri_t &uri : uris) {
        if ((err = httpd_register_uri_handler(server, &uri)) != ESP_OK) {
            ESP_LOGE(TAG, "URI %s failed: %s", uri.uri, esp_err_to_name(err));
            return false;
        }
    }

    httpd_config_t video_cfg = HTTPD_DEFAULT_CONFIG();
    video_cfg.server_port = 81;
    video_cfg.ctrl_port = 32769;
    video_cfg.stack_size = 8192;
    video_cfg.max_uri_handlers = 4;
    video_cfg.max_open_sockets = 4;
    video_cfg.lru_purge_enable = true;
    video_cfg.core_id = 0;
    video_cfg.task_priority = 3;
    if ((err = httpd_start(&video_server, &video_cfg)) == ESP_OK) {
        const httpd_uri_t video_uris[] = {
            {.uri = "/frame", .method = HTTP_GET, .handler = frame_handler, .user_ctx = &frame_tx_ctx[1]},
            {.uri = "/frame", .method = HTTP_OPTIONS, .handler = frame_options_handler, .user_ctx = nullptr},
        };
        video_server_ok = true;
        for (const httpd_uri_t &uri : video_uris) {
            if (httpd_register_uri_handler(video_server, &uri) != ESP_OK) {
                ESP_LOGW(TAG, "Video URI %s failed; tearing down :81, using :80 /frame fallback",
                         uri.uri);
                video_server_ok = false;
                break;
            }
        }
        if (!video_server_ok) {
            httpd_stop(video_server);
            video_server = nullptr;
            // Keep the binary object valid but detach it so publish never Gives
            // a server that is not serving /frame, and no handler uses a null.
            frame_tx_ctx[1].ready = nullptr;
        } else {
            ESP_LOGI(TAG, "Video HTTP server on port 81 (same SoftAP IP)");
        }
    } else {
        ESP_LOGW(TAG, "Video HTTP server (:81) failed (%s); using :80 /frame fallback",
                 esp_err_to_name(err));
        video_server = nullptr;
        video_server_ok = false;
        frame_tx_ctx[1].ready = nullptr;
    }
    // macOS leaves an access point the moment a browser opens it, because the
    // captive-portal check fails and eduroam is still the preferred network.
    // Answer every DNS name with this AP and serve the probe URLs above.
    if (xTaskCreatePinnedToCore(dns_server_task, "dns_srv", 4096, nullptr, 6, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "DNS server task failed");
        return false;
    }
    ESP_LOGI(TAG, "AP SSID: %s | password: %s | UI: http://192.168.4.1/ | video :%s | free internal %u",
             AP_SSID, AP_PASSWORD,
             video_server_ok ? "81" : "80-fallback",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    // Encode the first couple of frames even before a browser connects, so
    // the size and cost show up in the log and the first page load is ready.
    last_view_us = esp_timer_get_time();
    return true;
}

extern "C" void web_server_diag_take_counters(web_server_diag_counters_t *out)
{
    if (!out) return;
    out->publish_ok = __atomic_exchange_n(&diag_publish_ok, 0u, __ATOMIC_RELAXED);
    out->publish_reject_busy = __atomic_exchange_n(&diag_publish_busy, 0u, __ATOMIC_RELAXED);
    out->publish_reject_noview = __atomic_exchange_n(&diag_publish_noview, 0u, __ATOMIC_RELAXED);
    out->jpeg_ok = __atomic_exchange_n(&diag_jpeg_ok, 0u, __ATOMIC_RELAXED);
    out->http_frame_ok = __atomic_exchange_n(&diag_http_ok, 0u, __ATOMIC_RELAXED);
}

extern "C" void web_server_publish_frame(const uint16_t *rgb565, int width, int height,
                                          const camera_detection_summary_t *summary,
                                          const uint8_t *green_mask, const uint8_t *laser_mask,
                                          size_t mask_bytes)
{
    if (!rgb565 || !summary || !green_mask || !laser_mask || !jpeg_task_handle ||
        width != (int)STREAM_WIDTH || height != (int)STREAM_HEIGHT ||
        mask_bytes != MASK_BYTES) return;
    // Nobody is watching, so keep the detector on the camera instead of
    // copying a preview that would only be thrown away.
    const int64_t viewed_us = last_view_us;
    if (viewed_us == 0 || esp_timer_get_time() - viewed_us > 1500000) {
        __atomic_fetch_add(&diag_publish_noview, 1u, __ATOMIC_RELAXED);
        return;
    }
    // Single in-flight encode. Detection/FC never block here.
    if (__atomic_load_n(&encode_busy, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add(&diag_publish_busy, 1u, __ATOMIC_RELAXED);
        return;
    }
    __atomic_store_n(&encode_busy, 1, __ATOMIC_RELAXED);

    // Alternate slots so JPEG can finish reading while detection prepares the next.
    static int write_slot = 0;
    const int slot = write_slot;
    write_slot ^= 1;
    PreviewSlot &ps = preview_slots[slot];
    memcpy(ps.pixels, rgb565, PREVIEW_BYTES);
    memcpy(ps.green_mask, green_mask, MASK_BYTES);
    memcpy(ps.laser_mask, laser_mask, MASK_BYTES);
    ps.summary = *summary;
    // Detection (core 1) wrote these; flush before JPEG (core 0) reads.
    esp_cache_msync(ps.pixels, PREVIEW_BYTES,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    esp_cache_msync(ps.green_mask, MASK_BYTES,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    esp_cache_msync(ps.laser_mask, MASK_BYTES,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    __atomic_store_n(&preview_ready_slot, slot, __ATOMIC_RELEASE);
    xTaskNotifyGive(jpeg_task_handle);
    __atomic_fetch_add(&diag_publish_ok, 1u, __ATOMIC_RELAXED);
}
