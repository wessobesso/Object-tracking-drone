#include "web_server.h"

#include <stdio.h>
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
constexpr size_t PACKET_BYTES = HEADER_BYTES + MAX_JPEG_BYTES + MASK_BYTES * 2 + 2;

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
body{margin:0;background:#111;color:#eee;font:16px system-ui}header{padding:16px 12px 10px;text-align:center}h1{font-size:1.35rem;font-weight:600;margin:0}#stage{display:flex;justify-content:center;align-items:flex-start;gap:14px;padding:4px 16px 0}#view{width:min(760px,calc(100vw - 300px));height:auto;border:1px solid #3c3c3c;background:#000;display:block}#stats{width:240px;flex:0 0 240px;border:1px solid #3c3c3c;background:#1a1a1a;color:#9fd39f;border-radius:6px;padding:10px 12px;font:14px ui-monospace,SFMono-Regular,monospace;text-align:left;line-height:1.6}#masks{display:flex;justify-content:center;align-items:flex-start;gap:28px;padding:18px 16px 28px;flex-wrap:wrap}.mask{display:flex;flex-direction:column;align-items:center;gap:6px}.mask canvas{width:min(36vw,280px);height:auto;border:1px solid #3c3c3c;background:#000;image-rendering:pixelated}.mask div{color:#aaa;font-size:.85rem}
</style></head><body><header><h1>ESP32 Camera Feed</h1></header>
<div id="stage"><canvas id="view"></canvas><div id="stats"></div></div>
<div id="masks"><div class="mask"><canvas id="greenmask"></canvas><div>Green mask</div></div><div class="mask"><canvas id="lasermask"></canvas><div>Laser mask</div></div></div>
<script>
const canvas=document.getElementById('view'),ctx=canvas.getContext('2d',{alpha:false}),stats=document.getElementById('stats');
const greenCanvas=document.getElementById('greenmask'),laserCanvas=document.getElementById('lasermask');
const greenCtx=greenCanvas.getContext('2d',{alpha:false}),laserCtx=laserCanvas.getContext('2d',{alpha:false});
let last=performance.now(),shown=0,fpsText='— display FPS',greenImg=null,laserImg=null;
function u16(v,o){return v.getUint16(o,true)}
function dot(x,y,color){ctx.fillStyle=color;ctx.fillRect(x,y,2,2);}
function rect(v,o,color,label,dotColor){const x=u16(v,o),y=u16(v,o+2),w=u16(v,o+4),h=u16(v,o+6);if(!(w&&h))return;ctx.strokeStyle=color;ctx.lineWidth=2;ctx.strokeRect(x+.5,y+.5,w,h);ctx.fillStyle=color;ctx.font='9px monospace';ctx.fillText(label,x+2,Math.max(9,y-2));dot(x+((w-1)>>1),y+((h-1)>>1),dotColor);}
function drawMask(el,ictx,img,bytes,w,h,r,g,b){if(el.width!==w||el.height!==h){el.width=w;el.height=h;img=null;}if(!img)img=ictx.createImageData(w,h);const d=img.data,n=w*h;for(let i=0;i<n;i++){const on=(bytes[i>>3]>>(i&7))&1,o=i*4;d[o]=on?r:0;d[o+1]=on?g:0;d[o+2]=on?b:0;d[o+3]=255;}ictx.putImageData(img,0,0);return img;}
function showStats(lines){stats.replaceChildren(...lines.map(t=>{const d=document.createElement('div');d.textContent=t;return d;}));}
function centerLines(v,greenCount,flags){const lines=['\u00a0'];if(!greenCount)lines.push('Green: (—, —)');else{for(let i=0;i<greenCount;i++){const o=38+i*8,bw=u16(v,o+4),bh=u16(v,o+6);if(!(bw&&bh))continue;const name=greenCount>1?'Green '+(i+1):'Green';lines.push(name+': ('+(u16(v,o)+((bw-1)>>1))+', '+(u16(v,o+2)+((bh-1)>>1))+')');}}lines.push((flags&2)?'Laser: ('+u16(v,22)+', '+u16(v,24)+')':'Laser: (—, —)');return lines;}
ctx.imageSmoothingEnabled=true;
showStats(['Connecting to ESP32…']);
async function loop(){while(true){try{const r=await fetch('/frame?'+Date.now(),{cache:'no-store'});if(!r.ok)throw Error('Waiting for camera');const a=await r.arrayBuffer(),v=new DataView(a);if(a.byteLength<102||String.fromCharCode(...new Uint8Array(a,0,4))!=='GLD1')throw Error('Bad frame');const w=u16(v,4),h=u16(v,6),flags=u16(v,8),jpegLen=u16(v,34),greenCount=u16(v,36);if(jpegLen<2||102+jpegLen>a.byteLength)throw Error('Bad frame');if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}const bmp=await createImageBitmap(new Blob([a.slice(102,102+jpegLen)],{type:'image/jpeg'}));ctx.drawImage(bmp,0,0,w,h);bmp.close();for(let i=0;i<greenCount;i++)rect(v,38+i*8,'#00ff55','GREEN','#ff2bd6');if(flags&2)rect(v,26,'#ff3155','LASER','#39e7ff');const maskBytes=(w*h+7)>>3,maskAt=102+jpegLen;if(a.byteLength>=maskAt+maskBytes*2){const bytes=new Uint8Array(a);greenImg=drawMask(greenCanvas,greenCtx,greenImg,bytes.subarray(maskAt,maskAt+maskBytes),w,h,0,255,85);laserImg=drawMask(laserCanvas,laserCtx,laserImg,bytes.subarray(maskAt+maskBytes,maskAt+maskBytes*2),w,h,255,49,85);}shown++;const now=performance.now();if(now-last>1000){fpsText=(1000*shown/(now-last)).toFixed(1)+' display FPS';last=now;shown=0;}const heightAt=maskAt+maskBytes*2;const heightMm=a.byteLength>=heightAt+2?u16(v,heightAt):0;showStats([fpsText,greenCount+' green detected',(flags&2)?'laser found':'laser not found',...centerLines(v,greenCount,flags),heightMm?'Height: '+heightMm+' mm':'Height: —']);}catch(e){showStats([e.message]);await new Promise(r=>setTimeout(r,400));}}}
setTimeout(loop,400);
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
        paint_center_dot(rgb565,
                         summary->laser_left + (summary->laser_width - 1) / 2,
                         summary->laser_top + (summary->laser_height - 1) / 2, 0x07FF);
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
    put_u16(dst, HEADER_BYTES + jpg.len + MASK_BYTES * 2, height_mm);
    return HEADER_BYTES + jpg.len + MASK_BYTES * 2 + 2;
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
            last_jpeg_bytes = packet_bytes - HEADER_BYTES - MASK_BYTES * 2 - 2;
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
    config.max_uri_handlers = 16;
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
