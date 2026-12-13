/*
 * telemetry.h - Tier 2: 25 Hz JSON telemetry (UDP out) + command server (UDP in).
 */
#ifndef RE_TELEMETRY_H
#define RE_TELEMETRY_H

void *telemetry_thread(void *arg);   /* arg: app_t* */

#endif /* RE_TELEMETRY_H */
