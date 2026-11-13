#include "web_server.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_cache.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "fc_command_centre.h"
#include "fc_mavlink.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "img_converters.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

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
// Trailer: height_mm (2) + exposure (2) + bright_v (2) + dark_v (2) + hot (2).
constexpr size_t TRAILER_BYTES = 10;
constexpr size_t PACKET_BYTES = HEADER_BYTES + MAX_JPEG_BYTES + MASK_BYTES * 2 + TRAILER_BYTES;

extern "C" int greenlaser_current_exposure(void);
extern "C" void greenlaser_ae_telemetry(uint8_t *bright_v, uint8_t *dark_v,
                                        uint16_t *hot_permille);

SemaphoreHandle_t frame_mutex;
SemaphoreHandle_t frame_ready;
uint8_t *staging_packet;
uint8_t *published_packet;
uint8_t *transmit_packet;
uint16_t *preview_pixels;
camera_detection_summary_t preview_summary;
TaskHandle_t jpeg_task_handle;
volatile uint32_t encode_busy;
volatile int64_t last_view_us;
size_t published_bytes;
bool frame_available;
httpd_handle_t server;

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
#fc{max-width:980px;margin:0 auto 28px;padding:0 16px}#fc .panel{border:1px solid #3c3c3c;background:#1a1a1a;border-radius:6px;padding:14px 16px}#fc h2{margin:0 0 8px;font-size:1.1rem;font-weight:600}#fc .hint{color:#aaa;font-size:.85rem;margin:0 0 12px;line-height:1.45}#fc .row{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin:0 0 12px}#fc .pill{display:inline-block;border:1px solid #3c3c3c;border-radius:6px;padding:4px 10px;font:13px ui-monospace,SFMono-Regular,monospace;background:#141414}#fc .ok{color:#9fd39f;border-color:#2f5f2f}#fc .bad{color:#ff8f8f;border-color:#5f2f2f}#fc .warn{color:#e6c07b;border-color:#5f4f2f}#fc .motor{display:grid;grid-template-columns:88px 1fr 64px auto;gap:8px;align-items:center;margin:8px 0}#fc input[type=range]{width:100%}#fc .val{font:14px ui-monospace,SFMono-Regular,monospace;text-align:right}#fc .step{display:flex;gap:4px}#fc button{background:#222;color:#eee;border:1px solid #555;border-radius:6px;padding:8px 12px;font:14px system-ui;cursor:pointer}#fc button:disabled{opacity:.4;cursor:not-allowed}#fc button.danger{background:#3a1515;border-color:#8a3030;color:#ffb0b0}#fc button.go{background:#153a15;border-color:#308a30;color:#b0ffb0}#fc .actions{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}@media(max-width:720px){#view{width:100%}#stats{width:100%;flex-basis:auto}#fc .motor{grid-template-columns:72px 1fr;grid-template-areas:"label val" "slider slider" "step step"}#fc .motor .label{grid-area:label}#fc .motor input{grid-area:slider}#fc .motor .val{grid-area:val}#fc .motor .step{grid-area:step}}
</style></head><body><header><h1>ESP32 Camera Feed</h1></header>
<div id="stage"><canvas id="view"></canvas><div id="stats"></div></div>
<div id="masks"><div class="mask"><canvas id="greenmask"></canvas><div>Green mask</div></div><div class="mask"><canvas id="lasermask"></canvas><div>Laser mask</div></div></div>
<section id="fc"><div class="panel">
<h2>Stabilized Flight (STABILIZE)</h2>
<p class="hint"><b>RC ≠ motor-test ≠ ESC.</b> STABILIZE holds attitude only — <b>no position hold</b>. Mixing stays on ArduPilot; per-motor RPM scales apply to <b>Motor Test only</b> — match mixed motors in flight via AM32 ESC config. <b>Revoke Flight = one-click FORCE DISARM</b>. Throttle 0.1% steps: 0→1100; 0.1–100%→1131–1900 (full RC3 stick ≠ 100% thrust).</p>
<div class="row">
<span id="flLink" class="pill bad">Link: —</span>
<span id="flMode" class="pill">Mode: —</span>
<span id="flArmed" class="pill">ARM: —</span>
<span id="flFlight" class="pill">Flight: locked</span>
<span id="flThr" class="pill">RC thr: 0%</span>
<span id="flRcPwm" class="pill">RC µs: —</span>
<span id="flMotOut" class="pill">Motors: —</span>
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
<div class="panel" style="margin-top:14px">
<h2>Motor Test (props off)</h2>
<p class="hint">ArduPilot DO_MOTOR_TEST (one motor at a time). <b>Props off.</b> Logical cmd → sent PWM via per-motor scale: <code>sent = 1000 + (logical−1000) × scale</code>. Defaults M1–M3 = 1.00×, M4 = 0.60×. Scales apply to <b>motor test only</b> — not STABILIZE mixing. Equal eRPM ≠ equal thrust.</p>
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
<div class="motor"><div class="label">scale4</div><input id="s4" type="range" min="500" max="1500" value="600" disabled><div class="val" id="vs4">0.60×</div><div class="step"><button type="button" data-scale="4" data-delta="-25" disabled>-</button><button type="button" data-scale="4" data-delta="25" disabled>+</button></div></div>
<div class="row"><span id="fcSent" class="pill">Sent PWM: —</span></div>
<div class="row"><span id="fcRef" class="pill">Ref eRPM (M1–M3): —</span><span id="fcDiff" class="pill">ΔeRPM: —</span><span id="fcCal" class="pill">Cal: fixed scales</span></div>
<div class="actions">
<button type="button" id="btnEnable" class="go">Authorize Motor Test</button>
<button type="button" id="btnStop" class="danger" disabled>Stop Motors</button>
<button type="button" id="btnMatchRpm" disabled>Suggest scales from eRPM</button>
<button type="button" id="btnApplySuggest" class="go" disabled hidden>Apply suggested scales</button>
<button type="button" id="btnCancelSuggest" disabled hidden>Cancel preview</button>
<button type="button" id="btnDisarm" class="danger">DISARM / Lock</button>
</div>
<div class="row"><span id="fcSuggest" class="pill">Suggest: —</span></div>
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
function centerLines(v,greenCount,flags){const lines=['\u00a0'];if(!greenCount)lines.push('Green: (—, —)');else{for(let i=0;i<greenCount;i++){const o=38+i*8,bw=u16(v,o+4),bh=u16(v,o+6);if(!(bw&&bh))continue;const name=greenCount>1?'Green '+(i+1):'Green';lines.push(name+': ('+(u16(v,o)+((bw-1)>>1))+', '+(u16(v,o+2)+((bh-1)>>1))+')');}}lines.push((flags&2)?'Laser: ('+u16(v,22)+', '+u16(v,24)+')':'Laser: (—, —)');return lines;}
ctx.imageSmoothingEnabled=true;
showStats(['Connecting to ESP32…']);
async function loop(){while(true){try{const r=await fetch('/frame?'+Date.now(),{cache:'no-store'});if(!r.ok)throw Error('Waiting for camera');const a=await r.arrayBuffer(),v=new DataView(a);if(a.byteLength<102||String.fromCharCode(...new Uint8Array(a,0,4))!=='GLD1')throw Error('Bad frame');const w=u16(v,4),h=u16(v,6),flags=u16(v,8),jpegLen=u16(v,34),greenCount=u16(v,36);if(jpegLen<2||102+jpegLen>a.byteLength)throw Error('Bad frame');if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}const bmp=await createImageBitmap(new Blob([a.slice(102,102+jpegLen)],{type:'image/jpeg'}));ctx.drawImage(bmp,0,0,w,h);bmp.close();for(let i=0;i<greenCount;i++)rect(v,38+i*8,'#00ff55','GREEN','#ff2bd6');if(flags&2)rect(v,26,'#ff3155','LASER','#39e7ff',u16(v,22),u16(v,24));const maskBytes=(w*h+7)>>3,maskAt=102+jpegLen;if(a.byteLength>=maskAt+maskBytes*2){const bytes=new Uint8Array(a);greenImg=drawMask(greenCanvas,greenCtx,greenImg,bytes.subarray(maskAt,maskAt+maskBytes),w,h,0,255,85);laserImg=drawMask(laserCanvas,laserCtx,laserImg,bytes.subarray(maskAt+maskBytes,maskAt+maskBytes*2),w,h,255,49,85);}shown++;const now=performance.now();if(now-last>1000){fpsText=(1000*shown/(now-last)).toFixed(1)+' display FPS';last=now;shown=0;}const heightAt=maskAt+maskBytes*2;const heightMm=a.byteLength>=heightAt+2?u16(v,heightAt):0;const aeAt=heightAt+2;const hasAe=a.byteLength>=aeAt+8;const exp=hasAe?u16(v,aeAt):0;const brightV=hasAe?u16(v,aeAt+2):0;const darkV=hasAe?u16(v,aeAt+4):0;const hot=hasAe?u16(v,aeAt+6):0;showStats([fpsText,greenCount+' green detected',(flags&2)?'laser found':'laser not found',...centerLines(v,greenCount,flags),heightMm?'Height: '+heightMm+' mm':'Height: —',hasAe?'Exp: '+exp+'  bright/dark: '+brightV+'/'+darkV+'  hot: '+hot+'/1000':'Exp: —']);}catch(e){showStats([e.message]);await new Promise(r=>setTimeout(r,400));}}}
setTimeout(loop,400);

const motors=[1000,1000,1000,1000];
const scales=[1000,1000,1000,600];
let master=1000,testOn=false,flightOn=false,fcArmed=false,linked=false,posting=false,ignoreSync=false,thrPct=0,thrPosting=false,thrDirty=false,lastRpm=[0,0,0,0],escTelem=false,sampleRpm=[0,0,0,0],sampleLogical=[0,0,0,0],sampleValid=[false,false,false,false],pendingSuggest=null,lastSent=[1000,1000,1000,1000];
const el={link:document.getElementById('fcLink'),armed:document.getElementById('fcArmed'),test:document.getElementById('fcTest'),rpm:document.getElementById('fcRpm'),sent:document.getElementById('fcSent'),ref:document.getElementById('fcRef'),diff:document.getElementById('fcDiff'),cal:document.getElementById('fcCal'),status:document.getElementById('fcStatus'),suggest:document.getElementById('fcSuggest'),disarm:document.getElementById('btnDisarm'),master:document.getElementById('mMaster'),vMaster:document.getElementById('vMaster'),enable:document.getElementById('btnEnable'),stop:document.getElementById('btnStop'),match:document.getElementById('btnMatchRpm'),applySuggest:document.getElementById('btnApplySuggest'),cancelSuggest:document.getElementById('btnCancelSuggest'),m:[document.getElementById('m1'),document.getElementById('m2'),document.getElementById('m3'),document.getElementById('m4')],v:[document.getElementById('v1'),document.getElementById('v2'),document.getElementById('v3'),document.getElementById('v4')],s:[document.getElementById('s1'),document.getElementById('s2'),document.getElementById('s3'),document.getElementById('s4')],vs:[document.getElementById('vs1'),document.getElementById('vs2'),document.getElementById('vs3'),document.getElementById('vs4')],flLink:document.getElementById('flLink'),flMode:document.getElementById('flMode'),flArmed:document.getElementById('flArmed'),flFlight:document.getElementById('flFlight'),flThr:document.getElementById('flThr'),flRcPwm:document.getElementById('flRcPwm'),flMotOut:document.getElementById('flMotOut'),flAtt:document.getElementById('flAtt'),flStatus:document.getElementById('flStatus'),thr:document.getElementById('thrSlider'),thrVal:document.getElementById('thrVal'),thrMinus:document.getElementById('thrMinus'),thrPlus:document.getElementById('thrPlus'),btnFlight:document.getElementById('btnFlight'),btnArm:document.getElementById('btnArm'),btnFlightDisarm:document.getElementById('btnFlightDisarm'),btnThrZero:document.getElementById('btnThrZero')};
function clampMotor(v){return Math.max(1000,Math.min(2000,v|0))}
function clampScale(v){return Math.max(500,Math.min(1500,v|0))}
function clampThr(v){return Math.max(0,Math.min(1000,v|0))}
function thrLabel(v){return (clampThr(v)/10).toFixed(1)+'%'}
function scaleLabel(v){return (clampScale(v)/1000).toFixed(2)+'×'}
function paint(){el.master.value=master;el.vMaster.textContent=master;for(let i=0;i<4;i++){el.m[i].value=motors[i];el.v[i].textContent=motors[i];el.s[i].value=scales[i];el.vs[i].textContent=scaleLabel(scales[i])}el.thr.value=thrPct;el.thrVal.textContent=thrLabel(thrPct)}
function refreshSuggestChrome(){el.applySuggest.hidden=!pendingSuggest;el.cancelSuggest.hidden=!pendingSuggest;el.applySuggest.disabled=!pendingSuggest;el.cancelSuggest.disabled=!pendingSuggest}
function clearLiveSuggestOnly(){pendingSuggest=null;el.applySuggest.hidden=true;el.applySuggest.disabled=true;el.cancelSuggest.hidden=true;el.cancelSuggest.disabled=true;if(el.suggest)el.suggest.textContent='Suggest: —';refreshSuggestChrome()}
function clearSuggestPreview(){pendingSuggest=null;el.applySuggest.hidden=true;el.cancelSuggest.hidden=true;el.applySuggest.disabled=true;el.cancelSuggest.disabled=true;if(el.suggest)el.suggest.textContent='Suggest: —';refreshSuggestChrome()}
function computeSuggestFromSamples(){const idxs=[];for(let i=0;i<4;i++){if(sampleValid[i]&&sampleRpm[i]>0&&sampleLogical[i]>1000)idxs.push(i)}if(idxs.length<2)return null;const groups={};for(const i of idxs){const c=sampleLogical[i];(groups[c]||(groups[c]=[])).push(i)}let best=null,bestCmd=0;for(const c of Object.keys(groups)){const g=groups[c];if(g.length>=2&&(!best||g.length>best.length)){best=g;bestCmd=+c}}if(!best)return null;const refIdx=best.includes(0)?0:best[0];const refRpm=sampleRpm[refIdx];const proposed=scales.slice();const lines=[];for(const i of best){proposed[i]=clampScale(Math.round(1000*refRpm/sampleRpm[i]));lines.push('M'+(i+1)+': eRPM '+sampleRpm[i]+' @cmd '+bestCmd+' → scale '+proposed[i]+' ('+scaleLabel(proposed[i])+')')}return{proposed,cmd:bestCmd,motors:best.slice(),lines}}
function updateCalPills(){const live=escTelem?lastRpm:[0,0,0,0];const refLive=(live[0]>0&&live[1]>0&&live[2]>0)?Math.round((live[0]+live[1]+live[2])/3):0;el.ref.textContent=refLive?('Ref eRPM (M1–M3): '+refLive):'Ref eRPM (M1–M3): —';const diffs=live.map((r,i)=>r&&refLive?((r-refLive)>=0?'+':'')+(r-refLive):'—');el.diff.textContent='ΔeRPM: '+diffs.join('/');el.cal.textContent='Cal: fixed scales M4='+scaleLabel(scales[3])+' sent='+(lastSent[3]|0);el.cal.className='pill'}
function syncControls(){const canTest=!!(testOn&&linked&&!flightOn);const canSuggest=!!(canTest&&escTelem&&computeSuggestFromSamples());el.master.disabled=!canTest;el.stop.disabled=!canTest;el.match.disabled=!canSuggest;refreshSuggestChrome();for(const s of el.m)s.disabled=!canTest;for(const s of el.s)s.disabled=!canTest;document.querySelectorAll('#fc [data-motor],#fc [data-master],#fc [data-scale]').forEach(b=>b.disabled=!canTest);el.enable.disabled=!!flightOn;el.enable.textContent=testOn?'Revoke Motor Test':'Authorize Motor Test';el.enable.className=testOn?'danger':'go';
const canFlight=!!(flightOn&&linked&&!testOn);const canThr=!!(canFlight&&fcArmed);el.thr.disabled=!canThr;el.thrMinus.disabled=!canThr;el.thrPlus.disabled=!canThr;el.btnThrZero.disabled=!canThr;el.btnFlight.disabled=!!testOn;el.btnFlight.textContent=flightOn?'Revoke Flight':'Authorize Flight';el.btnFlight.className=flightOn?'danger':'go';el.btnArm.disabled=!(canFlight&&!fcArmed);el.btnArm.textContent=fcArmed?'ARMED':'ARM';el.btnFlightDisarm.disabled=!canFlight}
async function api(path,body){const opt={method:body?'POST':'GET',cache:'no-store',headers:{}};if(body){opt.headers['Content-Type']='application/json';opt.body=JSON.stringify(body)}const r=await fetch(path,opt);const t=await r.text();let j={};try{j=JSON.parse(t)}catch(e){}if(!r.ok)throw Error(j.error||t||('HTTP '+r.status));if(body&&j&&j.ok===false)throw Error(j.error||'Request failed');return j}
async function pushMotors(){if(!testOn||!linked||posting)return;posting=true;ignoreSync=true;try{await api('/api/fc/motors',{motors:motors.slice()})}catch(e){el.status.textContent='Status: '+e.message;el.status.className='pill bad'}finally{posting=false;setTimeout(()=>{ignoreSync=false},300)}}
async function pushScales(){if(!testOn||!linked||posting)return;posting=true;ignoreSync=true;try{await api('/api/fc/motor-scales',{scales:scales.slice()})}catch(e){el.status.textContent='Status: '+e.message;el.status.className='pill bad'}finally{posting=false;setTimeout(()=>{ignoreSync=false},300)}}
async function pushThr(){if(!flightOn||!linked||!fcArmed)return;if(thrPosting){thrDirty=true;return}thrPosting=true;ignoreSync=true;try{for(;;){if(!flightOn||!fcArmed){thrDirty=false;break}thrDirty=false;const send=thrPct;await api('/api/fc/throttle',{pct:send});if(!flightOn||!fcArmed){thrDirty=false;break}if(!thrDirty&&thrPct===send)break}}catch(e){el.flStatus.textContent='Status: '+e.message;el.flStatus.className='pill bad'}finally{thrPosting=false;thrDirty=false;setTimeout(()=>{ignoreSync=false},200)}}
function applyMaster(v){master=clampMotor(v);for(let i=0;i<4;i++)motors[i]=master;paint();pushMotors()}
function applyMotor(i,v){motors[i]=clampMotor(v);master=Math.min(...motors);paint();pushMotors()}
function applyScale(i,v){scales[i]=clampScale(v);paint();pushScales()}
function applyThr(v){thrPct=clampThr(v);paint();pushThr()}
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
el.disarm.addEventListener('click',async()=>{try{await api('/api/fc/disarm',{});testOn=false;flightOn=false;fcArmed=false;thrPct=0;master=1000;motors.fill(1000);clearSuggestPreview();paint();syncControls()}catch(e){alert(e.message)}});
el.enable.addEventListener('click',async()=>{try{if(!testOn){if(!linked){alert('FC link offline');return}if(flightOn){alert('Revoke flight first');return}if(!confirm('Props OFF. Authorize motor test?'))return;await api('/api/fc/motor-test',{enable:true});testOn=true;await pushScales()}else{await api('/api/fc/motor-test',{enable:false});testOn=false;master=1000;motors.fill(1000);clearSuggestPreview();paint()}syncControls()}catch(e){testOn=false;syncControls();alert(e.message)}});
el.stop.addEventListener('click',async()=>{master=1000;motors.fill(1000);clearSuggestPreview();paint();try{await api('/api/fc/stop',{})}catch(e){alert(e.message)}});
el.match.addEventListener('click',()=>{if(!escTelem){alert('No fresh ESC eRPM (telem >1s old or missing)');clearSuggestPreview();syncControls();return}const sug=computeSuggestFromSamples();if(!sug){alert('Need ≥2 motors sampled at the SAME logical cmd (spin each at the same cmd; Stop/Revoke/Disarm clears samples).');clearSuggestPreview();syncControls();return}pendingSuggest=sug;el.suggest.textContent='Preview @cmd '+sug.cmd+': '+sug.lines.join(' | ');syncControls()});
el.cancelSuggest.addEventListener('click',()=>{clearSuggestPreview();syncControls()});
el.applySuggest.addEventListener('click',async()=>{if(!pendingSuggest)return;if(!confirm('Apply these scales to motor test only?\n\n'+pendingSuggest.lines.join('\n')+'\n\nDoes NOT change ArduPilot mixing/PID. Equal RPM ≠ equal thrust.'))return;for(let i=0;i<4;i++)scales[i]=pendingSuggest.proposed[i];clearSuggestPreview();paint();await pushScales();syncControls()});
el.btnFlight.addEventListener('click',async()=>{try{if(!flightOn){if(!linked){alert('FC link offline');return}if(testOn){alert('Revoke motor test first');return}if(!confirm('Authorize STABILIZE flight?\n\nArduPilot will mix motors. Throttle starts at 0%. Explicit ARM required.\nProps off until arm/comms verified.'))return;await api('/api/fc/flight',{enable:true});flightOn=true;thrPct=0;thrDirty=false;paint();syncControls()}else{thrPct=0;thrDirty=false;flightOn=false;paint();syncControls();try{await api('/api/fc/flight',{enable:false});fcArmed=false;thrPct=0;thrDirty=false;paint();syncControls()}catch(e){thrPct=0;thrDirty=false;flightOn=false;paint();syncControls();alert('FORCE DISARM FAILED: '+e.message);}}}catch(e){flightOn=false;thrPct=0;thrDirty=false;syncControls();alert(e.message)}});
el.btnArm.addEventListener('click',async()=>{try{if(!confirm('ARM in STABILIZE? Throttle must stay at 0% until ready.'))return;thrPct=0;paint();await api('/api/fc/arm',{arm:true});thrPct=0;fcArmed=true;paint();syncControls();try{await api('/api/fc/throttle',{pct:0})}catch(e){}}catch(e){alert(e.message)}});
el.btnFlightDisarm.addEventListener('click',async()=>{try{thrPct=0;paint();await api('/api/fc/arm',{arm:false});fcArmed=false;syncControls()}catch(e){alert(e.message)}});
async function pollFc(){while(true){try{const s=await api('/api/fc/status');linked=!!s.fc_connected;testOn=!!s.motor_test_enabled;flightOn=!!s.flight_enabled;fcArmed=!!s.fc_armed;escTelem=!!s.esc_telem_valid;lastRpm=Array.isArray(s.esc_rpm)?s.esc_rpm.map(x=>x|0):[0,0,0,0];sampleRpm=Array.isArray(s.rpm_sample_rpm)?s.rpm_sample_rpm.map(x=>x|0):[0,0,0,0];sampleLogical=Array.isArray(s.rpm_sample_logical)?s.rpm_sample_logical.map(x=>x|0):[0,0,0,0];sampleValid=Array.isArray(s.rpm_sample_valid)?s.rpm_sample_valid.map(x=>!!x):[false,false,false,false];if((!escTelem||!testOn)&&pendingSuggest)clearLiveSuggestOnly();
el.link.textContent='Link: '+(linked?(s.fc_variant||'OK'):'offline');el.link.className='pill '+(linked?'ok':'bad');el.armed.textContent='FC ARM: '+(s.fc_armed?'ARMED':'disarmed');el.armed.className='pill '+(s.fc_armed?'warn':'ok');el.test.textContent='Motor test: '+(testOn?'ON':'locked');el.test.className='pill '+(testOn?'warn':'');
el.rpm.textContent=escTelem?('eRPM: '+lastRpm.join('/')):'eRPM: — (stale/missing)';el.rpm.className='pill '+(escTelem?'ok':'');
const sent=Array.isArray(s.motors_sent)?s.motors_sent:[0,0,0,0];lastSent=sent.map(x=>x|0);el.sent.textContent='Sent PWM: '+(sent[0]|0)+'/'+(sent[1]|0)+'/'+(sent[2]|0)+'/'+(sent[3]|0);
updateCalPills();
el.status.textContent='Status: '+(s.status||'—');el.status.className='pill '+(linked?'':'bad');
if(!pendingSuggest){const n=sampleValid.filter(Boolean).length;el.suggest.textContent=n?('Samples: '+[0,1,2,3].filter(i=>sampleValid[i]).map(i=>'M'+(i+1)+'@'+sampleLogical[i]+'='+sampleRpm[i]).join(' ')):('Suggest: —');}
el.flLink.textContent='Link: '+(linked?(s.fc_variant||'OK'):'offline');el.flLink.className='pill '+(linked?'ok':'bad');el.flMode.textContent='Mode: '+(s.flight_mode||'—');el.flMode.className='pill '+(s.flight_mode==='STABILIZE'?'ok':'');el.flArmed.textContent='ARM: '+(s.fc_armed?'ARMED':'disarmed');el.flArmed.className='pill '+(s.fc_armed?'warn':'ok');el.flFlight.textContent='Flight: '+(flightOn?'ON':'locked');el.flFlight.className='pill '+(flightOn?'warn':'');el.flThr.textContent='RC thr: '+thrLabel(s.throttle_pct|0);el.flRcPwm.textContent='RC µs: '+(s.rc_thr_pwm|0);const mo=Array.isArray(s.motor_out)?s.motor_out:[0,0,0,0];el.flMotOut.textContent='Motors: '+(mo[0]|0)+'/'+(mo[1]|0)+'/'+(mo[2]|0)+'/'+(mo[3]|0);el.flAtt.textContent='R/P/Y: '+(Number(s.roll_deg||0).toFixed(1))+' / '+(Number(s.pitch_deg||0).toFixed(1))+' / '+(Number(s.yaw_deg||0).toFixed(1));el.flStatus.textContent='Status: '+(s.status||'—');el.flStatus.className='pill '+(linked?'':'bad');
syncControls();if(!ignoreSync&&!posting&&testOn&&Array.isArray(s.motors)){for(let i=0;i<4;i++){motors[i]=clampMotor(s.motors[i]||1000);if(Array.isArray(s.motor_scale))scales[i]=clampScale(s.motor_scale[i]||1000)}master=clampMotor(s.master||Math.min(...motors));paint()}if(!ignoreSync&&!thrPosting&&flightOn){thrPct=fcArmed?clampThr(s.throttle_pct|0):0;paint()}}catch(e){linked=false;testOn=false;flightOn=false;escTelem=false;sampleValid=[false,false,false,false];clearSuggestPreview();el.link.textContent='Link: error';el.link.className='pill bad';el.flLink.textContent='Link: error';el.flLink.className='pill bad';el.status.textContent='Status: '+e.message;el.flStatus.textContent='Status: '+e.message;syncControls()}await new Promise(r=>setTimeout(r,400))}}
paint();syncControls();setTimeout(pollFc,500);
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
                    const camera_detection_summary_t *summary)
{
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
    // Masks are taken from the camera pixels, before the center dots are painted.
    uint8_t *mask_tmp = dst + HEADER_BYTES + MAX_JPEG_BYTES;
    custom_detection_write_masks(rgb565, (int)(STREAM_WIDTH * STREAM_HEIGHT),
                                 mask_tmp, mask_tmp + MASK_BYTES);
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
        // laser_x/y is the peak-bright core, not the box midpoint.
        paint_center_dot(rgb565, summary->laser_x, summary->laser_y, 0x07FF);
    }
    // The sample is native little-endian RGB565 after the detector's byte swap.
    // 4:2:0 keeps full luma detail and drops enough chroma for the radio.
    jpgSetRgb565BE(false);
    jpgSetChroma(CHROMA_420);
    JpgDest jpg = {dst + HEADER_BYTES, MAX_JPEG_BYTES, 0, false};
    const bool ok = fmt2jpg_cb((uint8_t *)rgb565, (size_t)width * STREAM_HEIGHT * sizeof(uint16_t),
                               STREAM_WIDTH, STREAM_HEIGHT, PIXFORMAT_RGB565, JPEG_QUALITY,
                               jpg_dest_write, &jpg);
    if (!ok || jpg.overflow || jpg.len < 2 || jpg.len > 0xffffu) return 0;
    put_u16(dst, 34, (uint16_t)jpg.len);
    memmove(dst + HEADER_BYTES + jpg.len, mask_tmp, MASK_BYTES * 2);
    uint16_t height_mm = 0;
    if (summary->laser_found && summary->laser_height_cm > 0.0f) {
        const float mm = summary->laser_height_cm * 10.0f;
        if (mm < 65535.0f) height_mm = (uint16_t)(mm + 0.5f);
    }
    const size_t trailer = HEADER_BYTES + jpg.len + MASK_BYTES * 2;
    put_u16(dst, trailer, height_mm);
    uint8_t bright_v = 0, dark_v = 0;
    uint16_t hot_permille = 0;
    greenlaser_ae_telemetry(&bright_v, &dark_v, &hot_permille);
    put_u16(dst, trailer + 2, (uint16_t)greenlaser_current_exposure());
    put_u16(dst, trailer + 4, bright_v);
    put_u16(dst, trailer + 6, dark_v);
    put_u16(dst, trailer + 8, hot_permille);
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

esp_err_t send_in_chunks(httpd_req_t *req, const uint8_t *data, size_t len)
{
    // Copied into internal RAM one segment at a time. A single 15 KB send
    // from PSRAM is what made the radio drop the Mac on the first page load.
    static uint8_t scratch[4096];
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    size_t offset = 0;
    while (offset < len) {
        size_t n = len - offset;
        if (n > sizeof(scratch)) n = sizeof(scratch);
        memcpy(scratch, data + offset, n);
        if (httpd_resp_send_chunk(req, reinterpret_cast<const char *>(scratch), n) != ESP_OK) {
            return ESP_FAIL;
        }
        offset += n;
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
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
    char json[2200];
    snprintf(json, sizeof(json),
             "{\"uart_ready\":%s,\"fc_connected\":%s,\"fc_armed\":%s,"
             "\"motor_test_enabled\":%s,\"flight_enabled\":%s,"
             "\"msp_arming_allowed\":%s,\"motors_allowed\":%s,"
             "\"fc_variant\":\"%s\",\"flight_mode\":\"%s\",\"status\":\"%s\","
             "\"uart_tx\":%d,\"uart_rx\":%d,"
             "\"throttle_pct\":%u,\"rc_thr_pwm\":%u,"
             "\"roll_deg\":%.2f,\"pitch_deg\":%.2f,\"yaw_deg\":%.2f,"
             "\"master\":%u,\"motors\":[%u,%u,%u,%u],"
             "\"motors_sent\":[%u,%u,%u,%u],"
             "\"motor_scale\":[%u,%u,%u,%u],"
             "\"esc_telem_valid\":%s,\"esc_rpm\":[%u,%u,%u,%u],"
             "\"rpm_sample_rpm\":[%u,%u,%u,%u],"
             "\"rpm_sample_logical\":[%u,%u,%u,%u],"
             "\"rpm_sample_valid\":[%s,%s,%s,%s],"
             "\"esc_diag\":{\"frames\":%u,\"ok\":%u,\"short\":%u,\"crc_fail\":%u,"
             "\"expire\":%u,\"last_len\":%u,\"last_rx_ms\":%u,"
             "\"last_rpm\":[%u,%u,%u,%u]},"
             "\"motor_out\":[%u,%u,%u,%u]}",
             st.uart_ready ? "true" : "false",
             st.fc_connected ? "true" : "false",
             st.fc_armed ? "true" : "false",
             st.motor_test_enabled ? "true" : "false",
             st.flight_enabled ? "true" : "false",
             st.msp_arming_allowed ? "true" : "false",
             st.motors_allowed ? "true" : "false",
             st.fc_variant[0] ? st.fc_variant : "",
             st.flight_mode[0] ? st.flight_mode : "—",
             st.status_text,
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
             (unsigned)st.rpm_sample_rpm[0], (unsigned)st.rpm_sample_rpm[1],
             (unsigned)st.rpm_sample_rpm[2], (unsigned)st.rpm_sample_rpm[3],
             (unsigned)st.rpm_sample_logical[0], (unsigned)st.rpm_sample_logical[1],
             (unsigned)st.rpm_sample_logical[2], (unsigned)st.rpm_sample_logical[3],
             st.rpm_sample_valid[0] ? "true" : "false",
             st.rpm_sample_valid[1] ? "true" : "false",
             st.rpm_sample_valid[2] ? "true" : "false",
             st.rpm_sample_valid[3] ? "true" : "false",
             (unsigned)ed.rx_frames, (unsigned)ed.rx_accepted,
             (unsigned)ed.rx_short, (unsigned)ed.rx_crc_fail,
             (unsigned)ed.expire_count, (unsigned)ed.last_payload_len,
             (unsigned)ed.last_rx_ms,
             (unsigned)ed.last_rpm[0], (unsigned)ed.last_rpm[1],
             (unsigned)ed.last_rpm[2], (unsigned)ed.last_rpm[3],
             (unsigned)st.motor_out[0], (unsigned)st.motor_out[1],
             (unsigned)st.motor_out[2], (unsigned)st.motor_out[3]);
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
        FC_MOTOR_SCALE_UNITY, FC_MOTOR_SCALE_M4_DEFAULT};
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
        return send_json(req, "{\"ok\":false,\"error\":\"Flight authorize failed (link/mode/motor-test)\"}");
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
    if (!frame_mutex || !frame_ready || !published_packet || !transmit_packet) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Frame buffer unavailable");
        return ESP_FAIL;
    }
    // Block until a frame newer than the last response is ready. Sending the
    // same JPEG again just fills the radio and drags the display rate down.
    if (xSemaphoreTake(frame_ready, pdMS_TO_TICKS(800)) != pdTRUE) {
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
    memcpy(transmit_packet, published_packet, published_bytes);
    const size_t send_bytes = published_bytes;
    xSemaphoreGive(frame_mutex);

    return send_in_chunks(req, transmit_packet, send_bytes);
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

// Compresses the latest 200x148 sample on core 0. Doing it here keeps the
// detector from stalling the camera; a synchronous encode was ~70 ms and
// pulled the whole pipeline down to about 10 FPS.
uint32_t preview_nonzero(int y0, int y1)
{
    uint32_t count = 0;
    for (int y = y0; y < y1; y += 2) {
        const uint16_t *row = preview_pixels + (size_t)y * STREAM_WIDTH;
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
    size_t last_jpeg_bytes = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // Drop any stale copy of the preview this core cached, then read the
        // lines the detector just wrote back to PSRAM.
        esp_cache_msync(preview_pixels, PREVIEW_BYTES,
                        ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
        const int64_t start_us = esp_timer_get_time();
        const size_t packet_bytes = build_packet(staging_packet, preview_pixels,
                                                  (int)STREAM_WIDTH, &preview_summary);
        const int64_t elapsed_us = esp_timer_get_time() - start_us;
        encode_total_us += elapsed_us;
        if (packet_bytes && frame_mutex &&
            xSemaphoreTake(frame_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            memcpy(published_packet, staging_packet, packet_bytes);
            published_bytes = packet_bytes;
            frame_available = true;
            last_jpeg_bytes = packet_bytes - HEADER_BYTES - MASK_BYTES * 2 - TRAILER_BYTES;
            xSemaphoreGive(frame_mutex);
            if (frame_ready) xSemaphoreGive(frame_ready);
        }
        __atomic_store_n(&encode_busy, 0, __ATOMIC_RELEASE);
        if (packet_bytes && (++encoded <= 2 || encoded % 30 == 0)) {
            ESP_LOGI(TAG, "Preview JPEG %u bytes, encode %.1f ms, pixels top/mid/bot %u/%u/%u",
                     (unsigned)last_jpeg_bytes,
                     encoded < 30 ? (float)elapsed_us / 1000.0f
                                  : (float)encode_total_us / 30.0f / 1000.0f,
                     (unsigned)preview_nonzero(0, 50),
                     (unsigned)preview_nonzero(50, 100),
                     (unsigned)preview_nonzero(100, (int)STREAM_HEIGHT));
            if (encoded % 30 == 0) encode_total_us = 0;
        }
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
    frame_ready = xSemaphoreCreateBinary();
    staging_packet = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    published_packet = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    transmit_packet = (uint8_t *)heap_caps_malloc(PACKET_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    preview_pixels = (uint16_t *)heap_caps_aligned_alloc(64, PREVIEW_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!frame_mutex || !frame_ready || !staging_packet || !published_packet ||
        !transmit_packet || !preview_pixels) {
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

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.stack_size = 8192;
    config.max_uri_handlers = 24;
    // Leave sockets for the DNS responder. The HTTP server also keeps three
    // sockets for itself, and lwIP only has ten total.
    config.max_open_sockets = 4;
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
        {.uri = "/frame", .method = HTTP_GET, .handler = frame_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/status", .method = HTTP_GET, .handler = fc_status_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motor-test", .method = HTTP_POST, .handler = fc_motor_test_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motors", .method = HTTP_POST, .handler = fc_motors_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/motor-scales", .method = HTTP_POST, .handler = fc_motor_scales_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/stop", .method = HTTP_POST, .handler = fc_stop_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/disarm", .method = HTTP_POST, .handler = fc_disarm_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/flight", .method = HTTP_POST, .handler = fc_flight_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/throttle", .method = HTTP_POST, .handler = fc_throttle_handler, .user_ctx = nullptr},
        {.uri = "/api/fc/arm", .method = HTTP_POST, .handler = fc_arm_handler, .user_ctx = nullptr},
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
    // macOS leaves an access point the moment a browser opens it, because the
    // captive-portal check fails and eduroam is still the preferred network.
    // Answer every DNS name with this AP and serve the probe URLs above.
    if (xTaskCreatePinnedToCore(dns_server_task, "dns_srv", 4096, nullptr, 6, nullptr, 1) != pdPASS) {
        ESP_LOGE(TAG, "DNS server task failed");
        return false;
    }
    ESP_LOGI(TAG, "AP SSID: %s | password: %s | live view: http://192.168.4.1/ | free internal %u",
             AP_SSID, AP_PASSWORD,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    // Encode the first couple of frames even before a browser connects, so
    // the size and cost show up in the log and the first page load is ready.
    last_view_us = esp_timer_get_time();
    return true;
}

extern "C" void web_server_publish_frame(const uint16_t *rgb565, int width, int height,
                                          const camera_detection_summary_t *summary)
{
    if (!rgb565 || !summary || !preview_pixels || !jpeg_task_handle ||
        width != (int)STREAM_WIDTH || height != (int)STREAM_HEIGHT) return;
    // Nobody is watching, so keep the detector on the camera instead of
    // copying a preview that would only be thrown away.
    const int64_t viewed_us = last_view_us;
    if (viewed_us == 0 || esp_timer_get_time() - viewed_us > 1500000) return;
    if (__atomic_load_n(&encode_busy, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&encode_busy, 1, __ATOMIC_RELAXED);
    memcpy(preview_pixels, rgb565, PREVIEW_BYTES);
    preview_summary = *summary;
    // The detector runs on the other core. Write the preview through to PSRAM
    // before the encoder reads it, or the browser gets the top few rows and black.
    esp_cache_msync(preview_pixels, PREVIEW_BYTES,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_TYPE_DATA);
    xTaskNotifyGive(jpeg_task_handle);
}
