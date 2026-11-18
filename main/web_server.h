#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "detection_api.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool web_server_start(void);
// Copies the latest sample + precomputed masks into a preview slot and
// notifies the JPEG task. Masks must already include enclosed-highlight fill.
// Detection/FC must never wait on this; drops are OK when encode is busy.
void web_server_publish_frame(const uint16_t *rgb565, int width, int height,
                              const camera_detection_summary_t *summary,
                              const uint8_t *green_mask, const uint8_t *laser_mask,
                              size_t mask_bytes);

// Cumulative publish/encode/HTTP counters since last snapshot (atomics).
typedef struct {
    uint32_t publish_ok;
    uint32_t publish_reject_busy;
    uint32_t publish_reject_noview;
    uint32_t jpeg_ok;
    uint32_t http_frame_ok;
} web_server_diag_counters_t;

void web_server_diag_take_counters(web_server_diag_counters_t *out);

#ifdef __cplusplus
}
#endif

#endif
