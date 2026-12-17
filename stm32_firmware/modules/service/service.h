#ifndef SERVICE_H
#define SERVICE_H

#include <stdint.h>

/* SERVICE mode (PLAN §7): held PA3 DIP toggle, active = pin low (pull-up).
 * While active: suspension holds NORMAL + svc_offset only, speed profiles
 * ignored, manual buttons allowed on top, calibration permitted.
 * The compressor module independently watches the PA3 edge to reset its
 * fault latches; this module owns the debounced level for control gating. */
void service_init(void);
void service_poll(uint32_t now_ms);
uint8_t service_active(void);

#endif
