#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "detection_api.h"

#ifdef __cplusplus
extern "C" {
#endif

bool web_server_start(void);
void web_server_publish_frame(const uint16_t *rgb565, int width, int height,
                             const camera_detection_summary_t *summary);

#ifdef __cplusplus
}
#endif

#endif
