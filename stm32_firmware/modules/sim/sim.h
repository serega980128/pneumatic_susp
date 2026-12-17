#ifndef SIM_H
#define SIM_H

#include <stdint.h>

/* Virtual bench plant (dev only, SETTINGS_CTRL_SIM_PLANT in settings).
 * Integrates corner heights/pressures + receiver from the live valve and
 * compressor outputs and overrides the corresponding g_adc channels, so
 * calibration wizard and classic control can be developed without hardware.
 * Sensor counts are derived from plant mm/bar through the learned calib
 * points when recorded, else through nominal points. */
void sim_init(void);
void sim_poll(uint32_t now_ms); /* no-op unless the sim flag is set */

#endif
