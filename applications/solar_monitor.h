#ifndef APPLICATIONS_SOLAR_MONITOR_H
#define APPLICATIONS_SOLAR_MONITOR_H

#include <rtthread.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float vin;
    float vout;
    float iin;
    float iout;
    float temp;
    float batv;
    float bati;
    float soc;
    rt_int8_t battery_state;
    rt_uint8_t power_source;
    rt_uint8_t battery_present;
    rt_uint8_t wifi_ready;
    rt_uint8_t tcp_ready;
} solar_monitor_data_t;

int solar_monitor_start(void);
void solar_monitor_oled_update_once(void);
void solar_monitor_set_power_data(float vin,
                                  float vout,
                                  float iin,
                                  float iout,
                                  float temp);
rt_err_t solar_monitor_parse_g474_frame(const char *frame);
void g474_trigger_iv_scan(void);

#ifdef __cplusplus
}
#endif

#endif
