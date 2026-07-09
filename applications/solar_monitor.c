#include "solar_monitor.h"

#include <board.h>
#include <rtdevice.h>
#include <rthw.h>

#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define ESP8266_UART_NAME          "uart1"
#define G474_UART_NAME             "uart2"

#define WIFI_SSID                  "300pro"
#define WIFI_PASSWORD              "12345678"
#define TCP_SERVER_IP              "115.159.33.216"
#define TCP_SERVER_PORT            9977
#define DEVICE_ID                  "dev001"

#define OLED_WIDTH                 128
#define OLED_HEIGHT                64
#define OLED_PAGES                 (OLED_HEIGHT / 8)
#define OLED_ADDR                  0x3CU

#define INA226_ADDR                0x40
#define INA226_REG_CONFIG          0x00
#define INA226_REG_SHUNT_VOLT      0x01
#define INA226_REG_BUS_VOLT        0x02
#define INA226_REG_CURRENT         0x04
#define INA226_REG_CALIBRATION     0x05

#define MAX17043_ADDR              0x36
#define MAX17043_REG_VCELL         0x02
#define MAX17043_REG_SOC           0x04
#define MAX17043_REG_MODE          0x06
#define MAX17043_REG_VERSION       0x08
#define MAX17043_MODE_QUICK_START  0x4000

#define INA226_SHUNT_RESISTOR_OHM  0.1f
#define INA226_CURRENT_LSB_A       0.0001f
#define INA226_NOISE_CURRENT_A     0.00001f
#define INA226_DEBUG_PRINT         1
#define INA226_DEBUG_INTERVAL_MS   1000U
#define MAX17043_SAMPLE_MS         1000U
#define MAX17043_WARMUP_SAMPLES    5U
#define MAX17043_VCELL_MIN_MV      2500
#define MAX17043_VCELL_MAX_MV      4500
#define MAX17043_ZERO_SOC_STREAK   3U
#define MAX17043_ZERO_SOC_REJECT_MV 3000
#define BATTERY_PRESENT_MIN_V      2.5f
#define BATTERY_PRESENT_CURRENT_A  0.005f
#define BATTERY_ABSENT_CONFIRM_COUNT 10U
#define BATTERY_CHARGE_THRESHOLD_A 0.02f
#define BATTERY_IDLE_THRESHOLD_A   0.02f
#define BATTERY_CAPACITY_MAH       3000.0f
#define SOC_KALMAN_Q               0.05f
#define SOC_KALMAN_R               4.0f
#define SOC_VOLTAGE_CORRECT_A      0.001f
#define SOC_KALMAN_R_ACTIVE        2.0f
#define SOC_KALMAN_R_IDLE          8.0f
#define SOC_DIRECTION_THRESHOLD_A  0.00002f
#define SOC_PREDICT_MIN_CURRENT_A  0.001f
#define SOC_SHUNT_VALID_RAW        20
#define SOC_ANCHOR_BLEND_ACTIVE    0.80f
#define SOC_ANCHOR_BLEND_IDLE      0.50f
#define SOC_VOLTAGE_BLEND_IDLE     0.08f
#define SOC_VOLTAGE_BLEND_ONLY     0.18f
#define SOC_OCV_MAX_CURRENT_A      0.05f
#define SOC_OCV_RECOVERY_BLEND     0.06f
#define SOC_PUBLIC_BLEND           0.35f
#define SOC_PUBLIC_BLEND_FAST      0.55f
#define SOC_PUBLIC_FAST_DELTA_PCT  2.0f
#define SOC_ANCHOR_LAG_DELTA_PCT   2.0f
#define STATE1_IB_THRESHOLD_A      0.190f
#define PV_ON_THRESHOLD_V          7.2f
#define PV_OFF_THRESHOLD_V         6.8f
#define RELAY_K1_PV_ON_THRESHOLD_V 7.0f
#define RELAY_K2_PV_ON_THRESHOLD_V 7.0f
#define RELAY_K2_PV_OFF_THRESHOLD_V 2.0f
#define RELAY_K3_PV_SWITCH_THRESHOLD_V 2.0f
#define BAT_SUPPLY_ENABLE          1
#define FORCE_ALL_SUPPLY_OFF       0
#define WIFI_THREAD_STACK_SIZE     2048
#define G474_THREAD_STACK_SIZE     3072
#define SENSOR_THREAD_STACK_SIZE   2048
#define OLED_THREAD_STACK_SIZE     4096

#define WIFI_THREAD_PRIORITY       18
#define G474_THREAD_PRIORITY       19
#define SENSOR_THREAD_PRIORITY     20
#define OLED_THREAD_PRIORITY       22

#define SENSOR_UPDATE_MS           200
#define OLED_UPDATE_MS             1000
#define TCP_UPLOAD_MS              5000
#define SENSOR_INIT_RETRY_MS       1000

/* I-V scan interval: 30s for debug, 300s (5min) for normal */
#define IV_SCAN_INTERVAL_MS         300000

#define PIN_DCDC_CTRL              GET_PIN(C, 3)
#define PIN_BAT_CTRL               GET_PIN(C, 2)
#define PIN_RELAY_K1               GET_PIN(A, 0)
#define PIN_RELAY_K2               GET_PIN(A, 5)
#define PIN_RELAY_K3               GET_PIN(A, 7)
#define PIN_RELAY_K4               GET_PIN(B, 2)
#define PIN_RELAY_SW               GET_PIN(A, 1)
#define SOFT_I2C_SCL_PIN           GET_PIN(B, 10)
#define SOFT_I2C_SDA_PIN           GET_PIN(B, 11)
#define SOFT_I2C_DELAY_US          4U
#define SOFT_I2C_TIMEOUT           20000U
static struct
{
    rt_device_t uart;
    rt_device_t g474_uart;
    rt_mutex_t data_lock;
    rt_mutex_t i2c_lock;
    solar_monitor_data_t data;
} g_monitor;

static rt_int16_t g_ina226_last_shunt_raw = 0;
static rt_uint16_t g_ina226_last_bus_raw = 0;
static float g_ina226_last_batv = 0.0f;
static float g_ina226_last_bati = 0.0f;

typedef struct
{
    int vcell_mv;
    int raw_soc_x10;
    int anchor_soc_x10;
    int samples_x10[5];
    rt_uint16_t version_raw;
    rt_uint8_t sample_count;
    rt_uint8_t fail_streak;
    rt_uint8_t warmup_count;
    rt_uint8_t zero_soc_streak;
    rt_bool_t transport_ok;
    rt_bool_t soc_valid;
} max17043_state_t;

static max17043_state_t g_max17043;

typedef enum
{
    POWER_PATH_UNKNOWN = 0,
    POWER_PATH_BATTERY,
    POWER_PATH_PV
} power_path_t;

static power_path_t g_power_path = POWER_PATH_UNKNOWN;
static rt_bool_t g_power_ctrl_ready = RT_FALSE;
static rt_bool_t g_relay_ctrl_ready = RT_FALSE;
static rt_bool_t g_relay_k2_on = RT_FALSE;
static volatile rt_uint32_t g_iv_recv_points = 0;
static volatile rt_uint32_t g_iv_send_count = 0;
static char g_iv_upload_buf[2048];
static volatile rt_bool_t g_iv_upload_pending = RT_FALSE;
static volatile rt_bool_t g_cloud_cmd_rx = RT_FALSE;
static volatile int g_uart1_diag = 0;  /* 0=none 1=data 2=+IPD */

static void relay_write(rt_base_t pin, rt_bool_t on)
{
    rt_pin_write(pin, on ? PIN_LOW : PIN_HIGH);
}

static char *trim_token(char *token)
{
    char *end;

    while ((*token == ' ') || (*token == '\t'))
    {
        token++;
    }

    end = token + strlen(token);
    while ((end > token) &&
           ((*(end - 1) == ' ') || (*(end - 1) == '\t') ||
            (*(end - 1) == '\r') || (*(end - 1) == '\n')))
    {
        end--;
    }
    *end = '\0';

    return token;
}

static long round_float_to_scaled(float value, long scale)
{
    float scaled = value * (float)scale;

    if (scaled >= 0.0f)
    {
        return (long)(scaled + 0.5f);
    }

    return (long)(scaled - 0.5f);
}

static long decimal_scale(rt_uint8_t decimals)
{
    switch (decimals)
    {
    case 0:
        return 1L;

    case 1:
        return 10L;

    case 2:
        return 100L;

    case 3:
        return 1000L;

    default:
        return 1L;
    }
}

static void format_scaled_text(char *buf,
                               rt_size_t len,
                               long scaled,
                               rt_uint8_t decimals,
                               rt_bool_t force_sign,
                               char suffix)
{
    long scale = decimal_scale(decimals);
    long abs_scaled = labs(scaled);
    long whole = abs_scaled / scale;
    long frac = abs_scaled % scale;
    char sign = '-';
    rt_bool_t show_sign = RT_FALSE;

    if (scaled >= 0)
    {
        sign = '+';
        show_sign = force_sign ? RT_TRUE : RT_FALSE;
    }
    else
    {
        show_sign = RT_TRUE;
    }

    if (decimals == 0)
    {
        if (suffix != '\0')
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld%c", sign, whole, suffix);
            }
            else
            {
                rt_snprintf(buf, len, "%ld%c", whole, suffix);
            }
        }
        else
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld", sign, whole);
            }
            else
            {
                rt_snprintf(buf, len, "%ld", whole);
            }
        }

        return;
    }

    if (decimals == 1)
    {
        if (suffix != '\0')
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld.%01ld%c", sign, whole, frac, suffix);
            }
            else
            {
                rt_snprintf(buf, len, "%ld.%01ld%c", whole, frac, suffix);
            }
        }
        else
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld.%01ld", sign, whole, frac);
            }
            else
            {
                rt_snprintf(buf, len, "%ld.%01ld", whole, frac);
            }
        }

        return;
    }

    if (decimals == 2)
    {
        if (suffix != '\0')
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld.%02ld%c", sign, whole, frac, suffix);
            }
            else
            {
                rt_snprintf(buf, len, "%ld.%02ld%c", whole, frac, suffix);
            }
        }
        else
        {
            if (show_sign)
            {
                rt_snprintf(buf, len, "%c%ld.%02ld", sign, whole, frac);
            }
            else
            {
                rt_snprintf(buf, len, "%ld.%02ld", whole, frac);
            }
        }

        return;
    }

    if (suffix != '\0')
    {
        if (show_sign)
        {
            rt_snprintf(buf, len, "%c%ld.%03ld%c", sign, whole, frac, suffix);
        }
        else
        {
            rt_snprintf(buf, len, "%ld.%03ld%c", whole, frac, suffix);
        }
    }
    else
    {
        if (show_sign)
        {
            rt_snprintf(buf, len, "%c%ld.%03ld", sign, whole, frac);
        }
        else
        {
            rt_snprintf(buf, len, "%ld.%03ld", whole, frac);
        }
    }
}

static void format_float_text(char *buf,
                              rt_size_t len,
                              float value,
                              rt_uint8_t decimals,
                              rt_bool_t force_sign,
                              char suffix)
{
    long scaled = round_float_to_scaled(value, decimal_scale(decimals));

    format_scaled_text(buf, len, scaled, decimals, force_sign, suffix);
}

static void format_battery_current_text(char *buf, rt_size_t len, float current_a)
{
    float abs_current = (current_a < 0.0f) ? -current_a : current_a;

    if (abs_current >= 1.0f)
    {
        format_float_text(buf, len, current_a, 2, RT_TRUE, 'A');
    }
    else if (abs_current >= 0.1f)
    {
        format_float_text(buf, len, current_a * 1000.0f, 0, RT_TRUE, 'm');
        buf[len - 2] = 'm';
        buf[len - 1] = 'A';
    }
    else if (abs_current >= 0.001f)
    {
        long ma = round_float_to_scaled(current_a, 1000L);
        rt_snprintf(buf, len, "%+ldmA", ma);
    }
    else
    {
        long ua = round_float_to_scaled(current_a, 1000000L);
        rt_snprintf(buf, len, "%+lduA", ua);
    }
}

static void format_soc_text(char *buf, rt_size_t len, float soc)
{
    long soc_value = round_float_to_scaled(soc, 1L);

    if (soc_value < 0L)
    {
        soc_value = 0L;
    }
    else if (soc_value > 100L)
    {
        soc_value = 100L;
    }

    rt_snprintf(buf, len, "%ld%%", soc_value);
}

static int get_upload_state1(float battery_current_a)
{
    return (battery_current_a > STATE1_IB_THRESHOLD_A) ? 1 : 0;
}

static void power_path_apply(power_path_t path)
{
    rt_uint8_t src = 0U;

    if (g_power_ctrl_ready == RT_FALSE)
    {
        return;
    }

    if (FORCE_ALL_SUPPLY_OFF)
    {
        rt_pin_write(PIN_DCDC_CTRL, PIN_LOW);
        rt_pin_write(PIN_BAT_CTRL, PIN_LOW);
        g_power_path = path;

        if (g_monitor.data_lock != RT_NULL)
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            g_monitor.data.power_source = 2U;
            rt_mutex_release(g_monitor.data_lock);
        }
        return;
    }

    if (path == POWER_PATH_PV)
    {
        rt_pin_write(PIN_DCDC_CTRL, PIN_HIGH);
        rt_pin_write(PIN_BAT_CTRL, PIN_LOW);
        src = 1U;
    }
    else
    {
        rt_pin_write(PIN_DCDC_CTRL, PIN_LOW);
        rt_pin_write(PIN_BAT_CTRL, BAT_SUPPLY_ENABLE ? PIN_HIGH : PIN_LOW);
        src = BAT_SUPPLY_ENABLE ? 0U : 2U;
    }

    g_power_path = path;

    if (g_monitor.data_lock != RT_NULL)
    {
        rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
        g_monitor.data.power_source = src;
        rt_mutex_release(g_monitor.data_lock);
    }
}

static void power_path_update(float pv_vin)
{
    if (g_power_ctrl_ready == RT_FALSE)
    {
        return;
    }

    if (g_power_path == POWER_PATH_UNKNOWN)
    {
        power_path_apply((pv_vin >= PV_ON_THRESHOLD_V) ? POWER_PATH_PV : POWER_PATH_BATTERY);
        return;
    }

    if ((g_power_path == POWER_PATH_BATTERY) && (pv_vin >= PV_ON_THRESHOLD_V))
    {
        power_path_apply(POWER_PATH_PV);
    }
    else if ((g_power_path == POWER_PATH_PV) && (pv_vin <= PV_OFF_THRESHOLD_V))
    {
        power_path_apply(POWER_PATH_BATTERY);
    }
}


static void relay_update(float pv_vin, float batv)
{
    if (g_relay_ctrl_ready == RT_FALSE)
    {
        return;
    }

    if (pv_vin > 7.0f)
    {
        relay_write(PIN_RELAY_K1, RT_TRUE);
        relay_write(PIN_RELAY_K2, RT_TRUE);
        relay_write(PIN_RELAY_K3, RT_FALSE);
    }
    else if (pv_vin >= 5.0f)
    {
        relay_write(PIN_RELAY_K1, RT_FALSE);
        relay_write(PIN_RELAY_K2, RT_TRUE);
        relay_write(PIN_RELAY_K3, RT_TRUE);
    }
    else
    {
        relay_write(PIN_RELAY_K1, RT_FALSE);
        relay_write(PIN_RELAY_K2, RT_FALSE);
        relay_write(PIN_RELAY_K3, RT_TRUE);
    }

    relay_write(PIN_RELAY_K4, RT_TRUE);
}
/* ---- G474 serial command helpers ---- */
static rt_err_t g474_send_cmd(const char *cmd)
{
    if (g_monitor.g474_uart == RT_NULL)
    {
        return -RT_ENOSYS;
    }
    return rt_device_write(g_monitor.g474_uart, 0, cmd, rt_strlen(cmd));
}

void g474_trigger_iv_scan(void)
{
    if (g_monitor.g474_uart == RT_NULL)
    {
        rt_kprintf("[IV] g474 uart not ready, skip\n");
        return;
    }
    {
        rt_err_t ret = g474_send_cmd("Z,9,4,2,1,T\r\n");
        if (ret > 0)
        {
            g_iv_send_count++;
            rt_kprintf("[IV] scan cmd sent (%d bytes)\n", (int)ret);
        }
        else
        {
            rt_kprintf("[IV] send failed\n");
        }
    }
}

static float estimate_soc_from_voltage(float batv)
{
    static const float voltage_table[] =
    {
        0.50f, 1.00f, 1.50f, 2.00f, 2.20f,
        2.40f, 2.60f, 2.80f, 3.00f, 3.20f,
        3.50f, 3.70f
    };
    static const float soc_table[] =
    {
        0.0f, 5.0f, 10.0f, 20.0f, 30.0f,
        40.0f, 50.0f, 60.0f, 70.0f, 80.0f,
        90.0f, 100.0f
    };
    rt_size_t i;

    if (batv <= voltage_table[0])
    {
        return soc_table[0];
    }

    for (i = 1; i < (sizeof(voltage_table) / sizeof(voltage_table[0])); i++)
    {
        if (batv <= voltage_table[i])
        {
            float v0 = voltage_table[i - 1];
            float v1 = voltage_table[i];
            float s0 = soc_table[i - 1];
            float s1 = soc_table[i];

            if (v1 <= v0)
            {
                return s1;
            }

            return s0 + ((batv - v0) * (s1 - s0) / (v1 - v0));
        }
    }

    return 100.0f;
}

static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float clamp_soc_pct(float value)
{
    if (value < 0.0f)
    {
        return 0.0f;
    }

    if (value > 100.0f)
    {
        return 100.0f;
    }

    return value;
}

static rt_bool_t soc_current_is_reliable(rt_bool_t ina_ok)
{
    if (ina_ok == RT_FALSE)
    {
        return RT_FALSE;
    }

    if ((g_ina226_last_shunt_raw >= SOC_SHUNT_VALID_RAW) ||
        (g_ina226_last_shunt_raw <= -SOC_SHUNT_VALID_RAW))
    {
        return RT_TRUE;
    }

    return RT_FALSE;
}

static rt_bool_t soc_current_is_idle(float current_a)
{
    return (abs_float(current_a) <= BATTERY_IDLE_THRESHOLD_A) ? RT_TRUE : RT_FALSE;
}

static rt_bool_t battery_present_infer(rt_bool_t ina_ok,
                                       float batv_ina,
                                       float bati,
                                       rt_bool_t max_ok,
                                       float batv_max)
{
    if ((g_power_path == POWER_PATH_BATTERY) &&
        (((ina_ok && (batv_ina >= BATTERY_PRESENT_MIN_V))) ||
         (max_ok && (batv_max >= BATTERY_PRESENT_MIN_V))))
    {
        return RT_TRUE;
    }

    if (max_ok && (batv_max >= BATTERY_PRESENT_MIN_V))
    {
        if (g_max17043.soc_valid ||
            (g_max17043.anchor_soc_x10 > 0) ||
            (g_max17043.raw_soc_x10 > 0))
        {
            return RT_TRUE;
        }
    }

    if (ina_ok && (batv_ina >= BATTERY_PRESENT_MIN_V))
    {
        if (abs_float(bati) >= BATTERY_PRESENT_CURRENT_A)
        {
            return RT_TRUE;
        }

        if (g_power_path == POWER_PATH_BATTERY)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static int clamp_pct_x10(int value)
{
    if (value < 0)
    {
        return 0;
    }

    if (value > 1000)
    {
        return 1000;
    }

    return value;
}

static int sort_and_get_median_x10(const int *samples, rt_uint8_t count)
{
    int temp[5];
    rt_uint8_t i;
    rt_uint8_t j;

    if ((samples == RT_NULL) || (count == 0U))
    {
        return 0;
    }

    if (count > 5U)
    {
        count = 5U;
    }

    for (i = 0; i < count; i++)
    {
        temp[i] = samples[i];
    }

    for (i = 0; i < count; i++)
    {
        for (j = (rt_uint8_t)(i + 1U); j < count; j++)
        {
            if (temp[j] < temp[i])
            {
                int swap = temp[i];
                temp[i] = temp[j];
                temp[j] = swap;
            }
        }
    }

    return temp[count / 2U];
}

static void max17043_state_reset(void)
{
    rt_memset(&g_max17043, 0, sizeof(g_max17043));
    g_max17043.warmup_count = MAX17043_WARMUP_SAMPLES;
}

static const rt_uint8_t font_6x8[][6] =
{
    {0x00,0x00,0x00,0x00,0x00,0x00}, /*   */
    {0x00,0x00,0x5F,0x00,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14,0x00}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12,0x00}, /* $ */
    {0x23,0x13,0x08,0x64,0x62,0x00}, /* % */
    {0x36,0x49,0x55,0x22,0x50,0x00}, /* & */
    {0x00,0x05,0x03,0x00,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14,0x00}, /* * */
    {0x08,0x08,0x3E,0x08,0x08,0x00}, /* + */
    {0x00,0x50,0x30,0x00,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08,0x00}, /* - */
    {0x00,0x60,0x60,0x00,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02,0x00}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E,0x00}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46,0x00}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31,0x00}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10,0x00}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39,0x00}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30,0x00}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03,0x00}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36,0x00}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E,0x00}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14,0x00}, /* = */
    {0x00,0x41,0x22,0x14,0x08,0x00}, /* > */
    {0x02,0x01,0x51,0x09,0x06,0x00}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E,0x00}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E,0x00}, /* A */
    {0x7F,0x49,0x49,0x49,0x36,0x00}, /* B */
    {0x3E,0x41,0x41,0x41,0x22,0x00}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C,0x00}, /* D */
    {0x7F,0x49,0x49,0x49,0x41,0x00}, /* E */
    {0x7F,0x09,0x09,0x09,0x01,0x00}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A,0x00}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F,0x00}, /* H */
    {0x00,0x41,0x7F,0x41,0x00,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01,0x00}, /* J */
    {0x7F,0x08,0x14,0x22,0x41,0x00}, /* K */
    {0x7F,0x40,0x40,0x40,0x40,0x00}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F,0x00}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F,0x00}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E,0x00}, /* O */
    {0x7F,0x09,0x09,0x09,0x06,0x00}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E,0x00}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46,0x00}, /* R */
    {0x46,0x49,0x49,0x49,0x31,0x00}, /* S */
    {0x01,0x01,0x7F,0x01,0x01,0x00}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F,0x00}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F,0x00}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F,0x00}, /* W */
    {0x63,0x14,0x08,0x14,0x63,0x00}, /* X */
    {0x07,0x08,0x70,0x08,0x07,0x00}, /* Y */
    {0x61,0x51,0x49,0x45,0x43,0x00}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20,0x00}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04,0x00}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40,0x00}, /* _ */
    {0x00,0x01,0x02,0x04,0x00,0x00}, /* ` */
    {0x20,0x54,0x54,0x54,0x78,0x00}, /* a */
    {0x7F,0x48,0x44,0x44,0x38,0x00}, /* b */
    {0x38,0x44,0x44,0x44,0x20,0x00}, /* c */
    {0x38,0x44,0x44,0x48,0x7F,0x00}, /* d */
    {0x38,0x54,0x54,0x54,0x18,0x00}, /* e */
    {0x08,0x7E,0x09,0x01,0x02,0x00}, /* f */
    {0x0C,0x52,0x52,0x52,0x3E,0x00}, /* g */
    {0x7F,0x08,0x04,0x04,0x78,0x00}, /* h */
    {0x00,0x44,0x7D,0x40,0x00,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00,0x00}, /* j */
    {0x7F,0x10,0x28,0x44,0x00,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78,0x00}, /* m */
    {0x7C,0x08,0x04,0x04,0x78,0x00}, /* n */
    {0x38,0x44,0x44,0x44,0x38,0x00}, /* o */
    {0x7C,0x14,0x14,0x14,0x08,0x00}, /* p */
    {0x08,0x14,0x14,0x18,0x7C,0x00}, /* q */
    {0x7C,0x08,0x04,0x04,0x08,0x00}, /* r */
    {0x48,0x54,0x54,0x54,0x20,0x00}, /* s */
    {0x04,0x3F,0x44,0x40,0x20,0x00}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C,0x00}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C,0x00}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C,0x00}, /* w */
    {0x44,0x28,0x10,0x28,0x44,0x00}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C,0x00}, /* y */
    {0x44,0x64,0x54,0x4C,0x44,0x00}, /* z */
    {0x00,0x08,0x36,0x41,0x00,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00,0x00}, /* | */
    {0x00,0x41,0x36,0x08,0x00,0x00}, /* } */
    {0x10,0x08,0x08,0x10,0x08,0x00}, /* ~ */
};

static const rt_uint8_t *oled_get_glyph(char c)
{
    if ((c < ' ') || (c > '~'))
    {
        c = ' ';
    }

    return font_6x8[c - ' '];
}

static void soft_i2c_delay(void)
{
    rt_hw_us_delay(SOFT_I2C_DELAY_US);
}

static void soft_i2c_scl(rt_base_t level)
{
    rt_pin_write(SOFT_I2C_SCL_PIN, level);
    soft_i2c_delay();
}

static void soft_i2c_sda(rt_base_t level)
{
    rt_pin_write(SOFT_I2C_SDA_PIN, level);
    soft_i2c_delay();
}

static rt_base_t soft_i2c_read_sda(void)
{
    return rt_pin_read(SOFT_I2C_SDA_PIN);
}

static void soft_i2c_bus_init(void)
{
    rt_pin_mode(SOFT_I2C_SCL_PIN, PIN_MODE_OUTPUT_OD);
    rt_pin_mode(SOFT_I2C_SDA_PIN, PIN_MODE_OUTPUT_OD);
    soft_i2c_scl(PIN_HIGH);
    soft_i2c_sda(PIN_HIGH);
}

static void soft_i2c_start(void)
{
    soft_i2c_sda(PIN_HIGH);
    soft_i2c_scl(PIN_HIGH);
    soft_i2c_sda(PIN_LOW);
    soft_i2c_scl(PIN_LOW);
}

static void soft_i2c_stop(void)
{
    soft_i2c_sda(PIN_LOW);
    soft_i2c_scl(PIN_HIGH);
    soft_i2c_sda(PIN_HIGH);
}

static void soft_i2c_bus_recover(void)
{
    rt_uint8_t i;

    rt_pin_mode(SOFT_I2C_SCL_PIN, PIN_MODE_OUTPUT_OD);
    rt_pin_mode(SOFT_I2C_SDA_PIN, PIN_MODE_OUTPUT_OD);
    soft_i2c_sda(PIN_HIGH);
    for (i = 0; i < 9; i++)
    {
        soft_i2c_scl(PIN_HIGH);
        soft_i2c_scl(PIN_LOW);
    }
    soft_i2c_stop();
}

static rt_err_t soft_i2c_wait_ack(void)
{
    rt_uint32_t timeout = SOFT_I2C_TIMEOUT;

    soft_i2c_sda(PIN_HIGH);
    soft_i2c_scl(PIN_HIGH);

    while (soft_i2c_read_sda() == PIN_HIGH)
    {
        if (timeout-- == 0U)
        {
            soft_i2c_scl(PIN_LOW);
            return -RT_ETIMEOUT;
        }

        soft_i2c_delay();
    }

    soft_i2c_scl(PIN_LOW);
    return RT_EOK;
}

static void soft_i2c_send_ack(rt_bool_t ack)
{
    soft_i2c_sda(ack ? PIN_LOW : PIN_HIGH);
    soft_i2c_scl(PIN_HIGH);
    soft_i2c_scl(PIN_LOW);
    soft_i2c_sda(PIN_HIGH);
}

static rt_err_t soft_i2c_write_byte(rt_uint8_t data)
{
    rt_uint8_t i;

    for (i = 0; i < 8U; i++)
    {
        soft_i2c_sda((data & 0x80U) ? PIN_HIGH : PIN_LOW);
        soft_i2c_scl(PIN_HIGH);
        soft_i2c_scl(PIN_LOW);
        data <<= 1;
    }

    return soft_i2c_wait_ack();
}

static rt_uint8_t soft_i2c_read_byte(rt_bool_t ack)
{
    rt_uint8_t i;
    rt_uint8_t data = 0;

    soft_i2c_sda(PIN_HIGH);
    for (i = 0; i < 8U; i++)
    {
        data <<= 1;
        soft_i2c_scl(PIN_HIGH);
        if (soft_i2c_read_sda() == PIN_HIGH)
        {
            data |= 0x01U;
        }
        soft_i2c_scl(PIN_LOW);
    }

    soft_i2c_send_ack(ack);
    return data;
}

static rt_err_t app_i2c_init(void)
{
    if (g_monitor.i2c_lock == RT_NULL)
    {
        g_monitor.i2c_lock = rt_mutex_create("i2c", RT_IPC_FLAG_FIFO);
        if (g_monitor.i2c_lock == RT_NULL)
        {
            return -RT_ENOMEM;
        }
    }

    soft_i2c_bus_init();
    return RT_EOK;
}

static rt_bool_t g_oled_recovery_needed = RT_FALSE;

static rt_err_t i2c_write_bytes(rt_uint8_t addr, const rt_uint8_t *data, rt_size_t size)
{
    rt_err_t ret = RT_EOK;
    rt_size_t i;

    if (data == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_mutex_take(g_monitor.i2c_lock, RT_WAITING_FOREVER);

    soft_i2c_start();
    ret = soft_i2c_write_byte((rt_uint8_t)(addr << 1));
    for (i = 0; (ret == RT_EOK) && (i < size); i++)
    {
        ret = soft_i2c_write_byte(data[i]);
    }
    soft_i2c_stop();

    rt_mutex_release(g_monitor.i2c_lock);

    if ((ret != RT_EOK) && (addr == OLED_ADDR))
    {
        g_oled_recovery_needed = RT_TRUE;
    }

    return ret;
}

static rt_err_t i2c_write_reg16(rt_uint8_t addr, rt_uint8_t reg, rt_uint16_t value)
{
    rt_uint8_t buf[3];

    buf[0] = reg;
    buf[1] = (rt_uint8_t)(value >> 8);
    buf[2] = (rt_uint8_t)(value & 0xFF);

    return i2c_write_bytes(addr, buf, sizeof(buf));
}

static rt_err_t i2c_read_reg16(rt_uint8_t addr, rt_uint8_t reg, rt_uint16_t *value)
{
    rt_uint8_t msb;
    rt_uint8_t lsb;
    rt_err_t ret = RT_EOK;

    if (value == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_mutex_take(g_monitor.i2c_lock, RT_WAITING_FOREVER);

    soft_i2c_start();
    ret = soft_i2c_write_byte((rt_uint8_t)(addr << 1));
    if (ret == RT_EOK)
    {
        ret = soft_i2c_write_byte(reg);
    }

    if (ret == RT_EOK)
    {
        soft_i2c_start();
        ret = soft_i2c_write_byte((rt_uint8_t)((addr << 1) | 0x01U));
    }

    if (ret == RT_EOK)
    {
        msb = soft_i2c_read_byte(RT_TRUE);
        lsb = soft_i2c_read_byte(RT_FALSE);
        *value = (rt_uint16_t)((msb << 8) | lsb);
    }

    soft_i2c_stop();
    rt_mutex_release(g_monitor.i2c_lock);
    return ret;
}

static rt_err_t oled_write_cmd(rt_uint8_t cmd)
{
    rt_uint8_t buf[2];

    buf[0] = 0x00;
    buf[1] = cmd;
    return i2c_write_bytes(OLED_ADDR, buf, sizeof(buf));
}

static rt_err_t oled_write_data_block(const rt_uint8_t *data, rt_size_t size)
{
    rt_uint8_t block[17];
    rt_size_t remain = size;
    rt_size_t offset = 0;

    block[0] = 0x40;
    while (remain)
    {
        rt_size_t chunk = (remain > 16) ? 16 : remain;
        rt_memcpy(&block[1], &data[offset], chunk);
        if (i2c_write_bytes(OLED_ADDR, block, chunk + 1) != RT_EOK)
        {
            return -RT_ERROR;
        }
        offset += chunk;
        remain -= chunk;
    }

    return RT_EOK;
}

static rt_err_t oled_set_pos(rt_uint8_t page, rt_uint8_t col);

static rt_err_t oled_clear(void)
{
    rt_uint8_t zeros[16];
    rt_uint8_t page;
    rt_uint8_t x;

    rt_memset(zeros, 0x00, sizeof(zeros));

    for (page = 0; page < OLED_PAGES; page++)
    {
        if (oled_set_pos(page, 0) != RT_EOK)
        {
            return -RT_ERROR;
        }

        for (x = 0; x < OLED_WIDTH; x = (rt_uint8_t)(x + sizeof(zeros)))
        {
            if (oled_write_data_block(zeros, sizeof(zeros)) != RT_EOK)
            {
                return -RT_ERROR;
            }
        }
    }

    return RT_EOK;
}

static void oled_show_char(rt_uint8_t col, rt_uint8_t page, char c)
{
    const rt_uint8_t *glyph;

    if ((col > (OLED_WIDTH - 6)) || (page >= OLED_PAGES))
    {
        return;
    }

    if ((c >= 'a') && (c <= 'z'))
    {
        c = (char)(c - 'a' + 'A');
    }

    glyph = oled_get_glyph(c);
    oled_set_pos(page, col);
    oled_write_data_block(glyph, 6);
}

static void oled_show_string(rt_uint8_t col, rt_uint8_t page, const char *text)
{
    while ((*text != '\0') && (col <= (OLED_WIDTH - 6)))
    {
        oled_show_char(col, page, *text);
        col = (rt_uint8_t)(col + 6);
        text++;
    }
}

static void oled_show_char_x2(rt_uint8_t col, rt_uint8_t page, char c)
{
    const rt_uint8_t *glyph;
    rt_uint8_t top[12];
    rt_uint8_t bottom[12];
    rt_uint8_t src_col;
    rt_uint8_t bit;

    if ((col > (OLED_WIDTH - 12)) || (page >= (OLED_PAGES - 1)))
    {
        return;
    }

    if ((c >= 'a') && (c <= 'z'))
    {
        c = (char)(c - 'a' + 'A');
    }

    glyph = oled_get_glyph(c);
    rt_memset(top, 0, sizeof(top));
    rt_memset(bottom, 0, sizeof(bottom));

    for (src_col = 0; src_col < 6U; src_col++)
    {
        for (bit = 0; bit < 8U; bit++)
        {
            rt_uint8_t mask = (rt_uint8_t)(1U << bit);
            rt_uint8_t dst_col = (rt_uint8_t)(src_col * 2U);

            if ((glyph[src_col] & mask) != 0U)
            {
                rt_uint8_t dst_row = (rt_uint8_t)(bit * 2U);

                if (dst_row < 8U)
                {
                    top[dst_col] |= (rt_uint8_t)(1U << dst_row);
                    top[dst_col + 1U] |= (rt_uint8_t)(1U << dst_row);
                }
                else
                {
                    bottom[dst_col] |= (rt_uint8_t)(1U << (dst_row - 8U));
                    bottom[dst_col + 1U] |= (rt_uint8_t)(1U << (dst_row - 8U));
                }

                dst_row++;
                if (dst_row < 8U)
                {
                    top[dst_col] |= (rt_uint8_t)(1U << dst_row);
                    top[dst_col + 1U] |= (rt_uint8_t)(1U << dst_row);
                }
                else
                {
                    bottom[dst_col] |= (rt_uint8_t)(1U << (dst_row - 8U));
                    bottom[dst_col + 1U] |= (rt_uint8_t)(1U << (dst_row - 8U));
                }
            }
        }
    }

    oled_set_pos(page, col);
    oled_write_data_block(top, sizeof(top));
    oled_set_pos((rt_uint8_t)(page + 1U), col);
    oled_write_data_block(bottom, sizeof(bottom));
}

static void oled_show_string_x2(rt_uint8_t col, rt_uint8_t page, const char *text)
{
    while ((*text != '\0') && (col <= (OLED_WIDTH - 12)))
    {
        oled_show_char_x2(col, page, *text);
        col = (rt_uint8_t)(col + 12U);
        text++;
    }
}

static void oled_clear_text_area(rt_uint8_t col, rt_uint8_t page, rt_uint8_t width_chars)
{
    rt_uint8_t i;

    for (i = 0; i < width_chars; i++)
    {
        oled_show_char((rt_uint8_t)(col + i * 6U), page, ' ');
    }
}

static void oled_write_field(rt_uint8_t col, rt_uint8_t page, rt_uint8_t width_chars, const char *text)
{
    oled_clear_text_area(col, page, width_chars);
    oled_show_string(col, page, text);
}

static void oled_clear_text_area_x2(rt_uint8_t col, rt_uint8_t page, rt_uint8_t width_chars)
{
    rt_uint8_t i;

    for (i = 0; i < width_chars; i++)
    {
        oled_show_char_x2((rt_uint8_t)(col + i * 12U), page, ' ');
    }
}

static void oled_write_field_x2(rt_uint8_t col, rt_uint8_t page, rt_uint8_t width_chars, const char *text)
{
    oled_clear_text_area_x2(col, page, width_chars);
    oled_show_string_x2(col, page, text);
}

static void oled_render_static_layout(void)
{
    oled_show_string(0, 0, "PV/BAT MON  VI:");
    oled_show_string(0, 1, "SOC :");
    oled_show_string(72, 1, "SRC:   ");
    oled_show_string(72, 2, "M :   ");
    oled_show_string(0, 3, "CMD:");
    oled_show_string(0, 4, "VB  :      WiFi:   ");
    oled_show_string(0, 5, "IB  :      TCP :   ");
    oled_show_string(0, 6, "VC  :   TMP:");
}

static void oled_show_fixed_test_values(void)
{
    oled_write_field(36, 1, 5, "88%");
    oled_write_field(96, 1, 3, "PV");
    oled_write_field(90, 2, 3, "ON");
    oled_write_field(36, 3, 7, "+123");
    oled_write_field(36, 4, 7, "4.00V");
    oled_write_field(90, 4, 3, "ON");
    oled_write_field(36, 5, 7, "+120mA");
    oled_write_field(90, 5, 3, "ON");
    oled_write_field(36, 6, 7, "3.98V");
}

static rt_err_t oled_set_pos(rt_uint8_t page, rt_uint8_t col)
{
    rt_err_t ret;

    ret = oled_write_cmd((rt_uint8_t)(0xB0 + page));
    if (ret != RT_EOK)
    {
        return ret;
    }

    ret = oled_write_cmd((rt_uint8_t)(0x00 + (col & 0x0F)));
    if (ret != RT_EOK)
    {
        return ret;
    }

    return oled_write_cmd((rt_uint8_t)(0x10 + ((col >> 4) & 0x0F)));
}

static rt_err_t oled_init(void)
{
    static const rt_uint8_t init_cmds[] =
    {
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF
    };
    rt_err_t ret = RT_EOK;
    rt_size_t i;

    if (app_i2c_init() != RT_EOK)
    {
        return -RT_ERROR;
    }

    rt_thread_mdelay(100);

    for (i = 0; (ret == RT_EOK) && (i < sizeof(init_cmds)); i++)
    {
        ret = oled_write_cmd(init_cmds[i]);
    }

    if (ret == RT_EOK)
    {
        ret = oled_clear();
    }

    if (ret == RT_EOK)
    {
        oled_render_static_layout();
        rt_kprintf("oled: init ok\n");
    }

    return ret;
}

static rt_err_t ina226_init(void)
{
    rt_uint16_t calibration;

    calibration = (rt_uint16_t)(0.00512f / (INA226_CURRENT_LSB_A * INA226_SHUNT_RESISTOR_OHM));

    if (i2c_write_reg16(INA226_ADDR, INA226_REG_CONFIG, 0x4527) != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (i2c_write_reg16(INA226_ADDR, INA226_REG_CALIBRATION, calibration) != RT_EOK)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
}

static rt_err_t max17043_init(void)
{
    rt_uint16_t version = 0U;

    if (i2c_read_reg16(MAX17043_ADDR, MAX17043_REG_VERSION, &version) != RT_EOK)
    {
        max17043_state_reset();
        return -RT_ERROR;
    }

    max17043_state_reset();
    g_max17043.version_raw = version;
    g_max17043.transport_ok = RT_TRUE;

    if ((version == 0x0000U) || (version == 0xFFFFU))
    {
        g_max17043.transport_ok = RT_FALSE;
        return -RT_ERROR;
    }

    if (i2c_write_reg16(MAX17043_ADDR, MAX17043_REG_MODE, MAX17043_MODE_QUICK_START) != RT_EOK)
    {
        g_max17043.transport_ok = RT_FALSE;
        return -RT_ERROR;
    }

    return RT_EOK;
}

static rt_err_t ina226_read_battery(float *batv, float *bati)
{
    rt_uint16_t bus_raw;
    rt_uint16_t shunt_raw;
    rt_int16_t shunt_signed;
    float current_from_shunt;

    if (i2c_read_reg16(INA226_ADDR, INA226_REG_BUS_VOLT, &bus_raw) != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (i2c_read_reg16(INA226_ADDR, INA226_REG_SHUNT_VOLT, &shunt_raw) != RT_EOK)
    {
        return -RT_ERROR;
    }

    shunt_signed = (rt_int16_t)shunt_raw;

    *batv = (float)bus_raw * 0.00125f;
    current_from_shunt = ((float)shunt_signed * 0.0000025f) / INA226_SHUNT_RESISTOR_OHM;
    /* IB = raw_shunt * 2.5uV / 0.1ohm, then flip sign to keep charge positive. */
    *bati = -current_from_shunt;
    g_ina226_last_bus_raw = bus_raw;
    g_ina226_last_shunt_raw = shunt_signed;
    g_ina226_last_batv = *batv;
    g_ina226_last_bati = *bati;

    return RT_EOK;
}

static rt_err_t max17043_read(float *soc, float *vcell)
{
    rt_uint16_t soc_raw;
    rt_uint16_t vcell_raw;
    int vcell_mv;
    int sample_x10;
    int median_x10;

    if (i2c_read_reg16(MAX17043_ADDR, MAX17043_REG_SOC, &soc_raw) != RT_EOK)
    {
        g_max17043.transport_ok = RT_FALSE;
        g_max17043.soc_valid = RT_FALSE;
        g_max17043.fail_streak++;
        return -RT_ERROR;
    }

    if (i2c_read_reg16(MAX17043_ADDR, MAX17043_REG_VCELL, &vcell_raw) != RT_EOK)
    {
        g_max17043.transport_ok = RT_FALSE;
        g_max17043.soc_valid = RT_FALSE;
        g_max17043.fail_streak++;
        return -RT_ERROR;
    }

    g_max17043.transport_ok = RT_TRUE;
    g_max17043.fail_streak = 0U;

    vcell_mv = ((((int)(vcell_raw >> 4)) * 125) + 50) / 100;
    sample_x10 = ((((int)(soc_raw >> 8) * 256) + (int)(soc_raw & 0x00FFU)) * 10) / 256;
    sample_x10 = clamp_pct_x10(sample_x10);

    g_max17043.vcell_mv = vcell_mv;
    g_max17043.raw_soc_x10 = sample_x10;

    if ((vcell_mv < MAX17043_VCELL_MIN_MV) || (vcell_mv > MAX17043_VCELL_MAX_MV))
    {
        g_max17043.soc_valid = RT_FALSE;
        return -RT_ERROR;
    }

    if ((sample_x10 <= 10) && (vcell_mv > MAX17043_ZERO_SOC_REJECT_MV))
    {
        if (g_ina226_last_bati > 0.0f)
        {
            if (g_max17043.anchor_soc_x10 > 0)
            {
            g_max17043.soc_valid = RT_TRUE;
            *soc = (float)g_max17043.anchor_soc_x10 / 10.0f;
            *vcell = (float)g_max17043.vcell_mv / 1000.0f;
            return RT_EOK;
            }
        }

        if (g_max17043.zero_soc_streak < 0xFFU)
        {
            g_max17043.zero_soc_streak++;
        }

        if (g_max17043.zero_soc_streak >= MAX17043_ZERO_SOC_STREAK)
        {
            if (g_max17043.anchor_soc_x10 > 0)
            {
                g_max17043.soc_valid = RT_TRUE;
                *soc = (float)g_max17043.anchor_soc_x10 / 10.0f;
                *vcell = (float)g_max17043.vcell_mv / 1000.0f;
                return RT_EOK;
            }

            g_max17043.soc_valid = RT_FALSE;
            return -RT_ERROR;
        }
    }
    else
    {
        g_max17043.zero_soc_streak = 0U;
    }

    if (g_max17043.sample_count < 5U)
    {
        g_max17043.samples_x10[g_max17043.sample_count++] = sample_x10;
    }
    else
    {
        rt_memmove(&g_max17043.samples_x10[0],
                   &g_max17043.samples_x10[1],
                   sizeof(g_max17043.samples_x10) - sizeof(g_max17043.samples_x10[0]));
        g_max17043.samples_x10[4] = sample_x10;
    }

    median_x10 = sort_and_get_median_x10(g_max17043.samples_x10, g_max17043.sample_count);

    if (g_max17043.anchor_soc_x10 == 0)
    {
        g_max17043.anchor_soc_x10 = median_x10;
    }
    else
    {
        g_max17043.anchor_soc_x10 = (g_max17043.anchor_soc_x10 * 7 + median_x10 * 3) / 10;
    }

    g_max17043.anchor_soc_x10 = clamp_pct_x10(g_max17043.anchor_soc_x10);

    if (g_max17043.warmup_count > 0U)
    {
        g_max17043.warmup_count--;
        if (g_max17043.anchor_soc_x10 > 0)
        {
            g_max17043.soc_valid = RT_TRUE;
        }
        else
        {
            g_max17043.soc_valid = RT_FALSE;
        }
    }
    else
    {
        g_max17043.soc_valid = RT_TRUE;
    }

    *soc = (float)g_max17043.anchor_soc_x10 / 10.0f;
    *vcell = (float)g_max17043.vcell_mv / 1000.0f;
    return RT_EOK;
}

static void solar_gpio_init(void)
{
    rt_pin_mode(PIN_DCDC_CTRL, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_BAT_CTRL, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_RELAY_K1, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_RELAY_K2, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_RELAY_K3, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_RELAY_K4, PIN_MODE_OUTPUT);
    rt_pin_mode(PIN_RELAY_SW, PIN_MODE_OUTPUT);

    relay_write(PIN_RELAY_K1, RT_TRUE);
    relay_write(PIN_RELAY_K2, RT_TRUE);
    relay_write(PIN_RELAY_K3, RT_FALSE);
    relay_write(PIN_RELAY_K4, RT_TRUE);
    rt_pin_write(PIN_RELAY_SW, PIN_LOW);

    g_relay_k2_on = RT_FALSE;
    g_relay_ctrl_ready = RT_TRUE;
    g_power_ctrl_ready = RT_TRUE;
    power_path_apply(POWER_PATH_BATTERY);
    relay_update(0.0f, 0.0f);
}

static rt_err_t esp8266_uart_init(void)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    g_monitor.uart = rt_device_find(ESP8266_UART_NAME);
    if (g_monitor.uart == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    cfg.baud_rate = BAUD_RATE_115200;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity = PARITY_NONE;
    cfg.bufsz = 256;

    rt_device_control(g_monitor.uart, RT_DEVICE_CTRL_CONFIG, &cfg);
    return rt_device_open(g_monitor.uart, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
}

static rt_err_t g474_uart_init(void)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    g_monitor.g474_uart = rt_device_find(G474_UART_NAME);
    if (g_monitor.g474_uart == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    cfg.baud_rate = BAUD_RATE_115200;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity = PARITY_NONE;
    cfg.bufsz = 2048;
    rt_device_control(g_monitor.g474_uart, RT_DEVICE_CTRL_CONFIG, &cfg);
    return rt_device_open(g_monitor.g474_uart, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
}

static void esp8266_flush_rx(void)
{
    char ch;

    if (g_monitor.uart == RT_NULL)
    {
        return;
    }

    while (rt_device_read(g_monitor.uart, 0, &ch, 1) == 1)
    {
    }
}

static rt_err_t esp8266_send_raw(const char *data)
{
    rt_size_t len;

    if ((g_monitor.uart == RT_NULL) || (data == RT_NULL))
    {
        return -RT_ERROR;
    }

    len = rt_strlen(data);
    if (rt_device_write(g_monitor.uart, 0, data, len) != len)
    {
        return -RT_ERROR;
    }

    return RT_EOK;
}


static rt_err_t esp8266_wait_token(const char *token, rt_int32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();
    rt_tick_t timeout = rt_tick_from_millisecond(timeout_ms);
    char resp[256];
    rt_size_t used = 0;

    rt_memset(resp, 0, sizeof(resp));

    while ((rt_tick_get() - start) < timeout)
    {
        char ch;

        if (rt_device_read(g_monitor.uart, 0, &ch, 1) == 1)
        {
            if (used < (sizeof(resp) - 1))
            {
                resp[used++] = ch;
                resp[used] = '\0';
            }
            else
            {
                rt_memmove(resp, &resp[1], sizeof(resp) - 2);
                resp[sizeof(resp) - 2] = ch;
                resp[sizeof(resp) - 1] = '\0';
            }

            /* --- check for unsolicited +IPD cloud command --- */
            {
                char *ipd = strstr(resp, "+IPD,");
                if (ipd != RT_NULL)
                {
                    char *p = ipd + 5;
                    rt_int32_t ipd_len = 0;
                    while (*p >= '0' && *p <= '9')
                    {
                        ipd_len = ipd_len * 10 + (*p - '0');
                        p++;
                    }
                    if (*p == ':' && ipd_len > 0 && ipd_len < 128)
                    {
                        char *data = p + 1;
                        rt_int32_t data_avail = (rt_int32_t)(resp + used - data);
                        if (data_avail >= ipd_len)
                        {
                            char tmp[128];
                            rt_memcpy(tmp, data, ipd_len);
                            tmp[ipd_len] = '\0';
                            g_uart1_diag = 2;
                            rt_kprintf("[cloud] recv: %s\n", tmp);
                            if (rt_strncmp(tmp, "Z,", 2) == 0)
                            {
                                g474_send_cmd(tmp);
                                g474_send_cmd("\r\n");
                                g_iv_send_count++;
                                g_cloud_cmd_rx = RT_TRUE;
                                rt_kprintf("[cloud] IV scan triggered\n");
                            }
                            /* remove +IPD from resp so token match still works */
                            rt_int32_t tail = (rt_int32_t)(data + ipd_len - resp);
                            rt_memmove(ipd, resp + tail, used - tail);
                            used -= (tail - (rt_int32_t)(ipd - resp));
                            resp[used] = '\0';
                        }
                    }
                }
            }
            /* --- end +IPD check --- */

            if (strstr(resp, token) != RT_NULL)
            {
                /* check for trailing +IPD that arrived after token */
                {
                    char *ipd = strstr(resp, "+IPD,");
                    if (ipd != RT_NULL)
                    {
                        char *p = ipd + 5;
                        rt_int32_t ipd_len = 0;
                        while (*p >= '0' && *p <= '9') { ipd_len = ipd_len * 10 + (*p - '0'); p++; }
                        if (*p == ':' && ipd_len > 0 && ipd_len < 128)
                        {
                            char *data = p + 1;
                            rt_int32_t data_avail = (rt_int32_t)(resp + used - data);
                            if (data_avail >= ipd_len)
                            {
                                char tmp[128];
                                rt_memcpy(tmp, data, ipd_len);
                                tmp[ipd_len] = '\0';
                                g_uart1_diag = 2;
                            rt_kprintf("[cloud] recv: %s\n", tmp);
                                if (rt_strncmp(tmp, "Z,", 2) == 0)
                                {
                                    g474_send_cmd(tmp);
                                    g474_send_cmd("\r\n");
                                    g_iv_send_count++;
                                    g_cloud_cmd_rx = RT_TRUE;
                                    rt_kprintf("[cloud] IV scan triggered\n");
                                }
                            }
                        }
                    }
                }
                return RT_EOK;
            }
            if ((strstr(resp, "ERROR") != RT_NULL) || (strstr(resp, "FAIL") != RT_NULL))
            {
                return -RT_ERROR;
            }
        }
        else
        {
            rt_thread_mdelay(10);
        }
    }

    return -RT_ETIMEOUT;
}

static void esp8266_poll_cloud_cmd(void)
{
    char ch;
    char buf[128];
    rt_size_t idx = 0;
    rt_int32_t len = 0;
    rt_bool_t in_data = RT_FALSE;
    rt_tick_t deadline = rt_tick_get() + rt_tick_from_millisecond(100);

    if (g_monitor.uart == RT_NULL) return;

    rt_memset(buf, 0, sizeof(buf));

    while (rt_tick_get() < deadline)
    {
        if (rt_device_read(g_monitor.uart, 0, &ch, 1) != 1)
        {
            rt_thread_mdelay(5);
            continue;
        }
        g_uart1_diag = 1;
        rt_kprintf("[dbg] 0x%02X", (unsigned char)ch); if (ch >= 32 && ch < 127) rt_kprintf(" '%c'", ch); rt_kprintf("\r\n");

        if (!in_data)
        {
            if (idx < (sizeof(buf) - 1))
                buf[idx++] = ch;
            else
            {
                rt_memmove(buf, &buf[1], sizeof(buf) - 2);
                buf[sizeof(buf) - 2] = ch;
            }
            buf[idx] = '\0';

            if (strstr(buf, "+IPD,") != RT_NULL)
            {
                char *p = strstr(buf, "+IPD,") + 5;
                len = 0;
                while (*p >= '0' && *p <= '9')
                {
                    len = len * 10 + (*p - '0');
                    p++;
                }
                if (*p == ':')
                {
                    in_data = RT_TRUE;
                    /* save data bytes already after the colon */
                    {
                        const char *tail = p + 1;
                        rt_size_t tail_len = rt_strlen(tail);
                        if (tail_len > 0 && tail_len < sizeof(buf))
                        {
                            rt_memmove(buf, tail, tail_len);
                            idx = tail_len;
                        }
                        else
                        {
                            idx = 0;
                            rt_memset(buf, 0, sizeof(buf));
                        }
                    }
                }
            }
        }
        else
        {
            if (idx < (rt_size_t)len && idx < (sizeof(buf) - 1))
            {
                buf[idx++] = ch;
            }
            if (idx >= (rt_size_t)len)
            {
                buf[idx] = '\0';
                rt_kprintf("[cloud] recv: %s\n", buf);
                if (rt_strncmp(buf, "Z,", 2) == 0)
                {
                    g474_send_cmd(buf);
                    g474_send_cmd("\r\n");
                    g_iv_send_count++;
                    g_cloud_cmd_rx = RT_TRUE;
                    rt_kprintf("[cloud] IV scan triggered\n");
                }
                else if (rt_strncmp(buf, "SW,", 3) == 0)
                {
                    rt_pin_write(PIN_RELAY_SW, buf[3] == '1' ? PIN_HIGH : PIN_LOW);
                    rt_kprintf("[cloud] relay SW -> %c\n", buf[3]);
                }
                return;
            }
        }
    }
}

static rt_err_t esp8266_send_cmd(const char *cmd, const char *expect, rt_int32_t timeout_ms)
{
    if (cmd == RT_NULL)
    {
        return -RT_EINVAL;
    }

    esp8266_flush_rx();
    if (esp8266_send_raw(cmd) != RT_EOK)
    {
        return -RT_ERROR;
    }
    if (esp8266_send_raw("\r\n") != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (expect == RT_NULL)
    {
        return RT_EOK;
    }

    return esp8266_wait_token(expect, timeout_ms);
}

static rt_err_t esp8266_connect_wifi(void)
{
    char cmd[128];

    if (strcmp(WIFI_SSID, "YOUR_WIFI_SSID") == 0)
    {
        return -RT_ERROR;
    }

    if (esp8266_send_cmd("AT", "OK", 1000) != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (esp8266_send_cmd("ATE0", "OK", 1000) != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (esp8266_send_cmd("AT+CWMODE=1", "OK", 2000) != RT_EOK)
    {
        return -RT_ERROR;
    }

    rt_snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASSWORD);
    return esp8266_send_cmd(cmd, "WIFI GOT IP", 20000);
}

static rt_err_t esp8266_connect_tcp(void)
{
    char cmd[96];

    if (esp8266_send_cmd("AT+CIPMUX=0", "OK", 2000) != RT_EOK)
    {
        return -RT_ERROR;
    }

    rt_snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d", TCP_SERVER_IP, TCP_SERVER_PORT);
    return esp8266_send_cmd(cmd, "CONNECT", 10000);
}

static rt_err_t esp8266_send_tcp_payload(const char *payload)
{
    char cmd[32];
    rt_size_t payload_len;

    if (payload == RT_NULL)
    {
        return -RT_EINVAL;
    }

    payload_len = rt_strlen(payload);
    rt_snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d", (int)payload_len);

    if (esp8266_send_cmd(cmd, ">", 5000) != RT_EOK)
    {
        return -RT_ERROR;
    }

    if (esp8266_send_raw(payload) != RT_EOK)
    {
        return -RT_ERROR;
    }

    return esp8266_wait_token("SEND OK", 5000);
}

rt_err_t solar_monitor_parse_g474_frame(const char *frame)
{
    char local[128];
    char *tokens[7];
    char *cursor;
    char *comma;
    float values[5];
    rt_size_t index;

    if (frame == RT_NULL)
    {
        return -RT_EINVAL;
    }

    rt_strncpy(local, frame, sizeof(local) - 1);
    local[sizeof(local) - 1] = '\0';

    index = 0;
    cursor = local;
    while ((cursor != RT_NULL) && (index < (sizeof(tokens) / sizeof(tokens[0]))))
    {
        comma = strchr(cursor, ',');
        if (comma != RT_NULL)
        {
            *comma = '\0';
        }

        tokens[index++] = trim_token(cursor);

        if (comma == RT_NULL)
        {
            cursor = RT_NULL;
        }
        else
        {
            cursor = comma + 1;
        }
    }

    if (index != 7)
    {
        return -RT_ERROR;
    }

    if ((strcmp(tokens[0], "S") != 0) || (strcmp(tokens[6], "Y") != 0))
    {
        return -RT_ERROR;
    }

    for (index = 0; index < 5; index++)
    {
        char *end = RT_NULL;

        values[index] = strtof(tokens[index + 1], &end);
        if ((end == tokens[index + 1]) || (*trim_token(end) != '\0'))
        {
            return -RT_ERROR;
        }
    }

    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
    g_monitor.data.vin = values[0];
    g_monitor.data.vout = values[1];
    g_monitor.data.iin = values[2];
    g_monitor.data.iout = values[3];
    g_monitor.data.temp = values[4];
    rt_mutex_release(g_monitor.data_lock);

    power_path_update(values[0]);
    relay_update(values[0], g_ina226_last_batv);

    return RT_EOK;
}

/* ---- parse I-V curve frame from G474 ----
   Format: ASTART,v1,i1,v2,i2,...,vn,in,OVER */
static void solar_monitor_parse_iv_frame(const char *frame)
{
    const char *p;
    rt_size_t count;

    /* skip "ASTART," header */
    p = frame + 7;
    count = 0;

    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);

    while (*p != '\0')
    {
        const char *comma;
        float vin, iin;

        comma = strchr(p, ',');
        if (comma == RT_NULL)
        {
            break;
        }
        vin = strtof(p, RT_NULL);
        p = comma + 1;

        comma = strchr(p, ',');
        if (comma == RT_NULL)
        {
            break;
        }
        iin = strtof(p, RT_NULL);
        p = comma + 1;

        /* stop at OVER marker */
        if (rt_strncmp(p, "OVER", 4) == 0)
        {
            break;
        }

        (void)vin;
        (void)iin;
        count++;
        g_iv_recv_points++;
    }

    rt_mutex_release(g_monitor.data_lock);

    /* queue IV frame for TCP upload to server */
    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
    rt_strncpy(g_iv_upload_buf, frame, sizeof(g_iv_upload_buf) - 1);
    g_iv_upload_buf[sizeof(g_iv_upload_buf) - 1] = '\0';
    g_iv_upload_pending = RT_TRUE;
    rt_mutex_release(g_monitor.data_lock);

    (void)count;
}

static void sensor_thread_entry(void *parameter)
{
    float soc_est = 50.0f;
    float soc_public_pct = 50.0f;
    rt_bool_t soc_inited = RT_FALSE;
    rt_uint32_t debug_counter = 0U;
    rt_uint32_t ina_retry_elapsed = 0U;
    rt_uint32_t max_retry_elapsed = 0U;
    rt_uint8_t battery_absent_streak = 0U;
    rt_bool_t battery_present_hold = RT_FALSE;

    RT_UNUSED(parameter);

    while (1)
    {
        float pv_vin = 0.0f;
        float batv_ina = 0.0f;
        float bati = 0.0f;
        float soc = 0.0f;
        float batv_max = 0.0f;
        float final_batv = 0.0f;
        float current_abs = 0.0f;
        float soc_pred = 0.0f;
        float soc_anchor = 0.0f;
        float soc_ocv = 0.0f;
        float dt_hour = (float)SENSOR_UPDATE_MS / 3600000.0f;
        float relay_batv = 0.0f;
        rt_bool_t ina_ok = RT_FALSE;
        rt_bool_t max_ok = RT_FALSE;
        rt_bool_t anchor_ok = RT_FALSE;
        rt_bool_t ocv_ok = RT_FALSE;
        rt_bool_t predict_valid = RT_FALSE;
        rt_bool_t battery_present = RT_FALSE;
        rt_int8_t battery_state = 0;

        if (ina226_read_battery(&batv_ina, &bati) == RT_EOK)
        {
            ina_ok = RT_TRUE;
            ina_retry_elapsed = 0U;
        }
        else
        {
            ina_retry_elapsed += SENSOR_UPDATE_MS;
            if (ina_retry_elapsed >= SENSOR_INIT_RETRY_MS)
            {
                ina226_init();
                ina_retry_elapsed = 0U;
            }
        }

        if (max17043_read(&soc, &batv_max) == RT_EOK)
        {
            max_ok = RT_TRUE;
            max_retry_elapsed = 0U;
        }
        else
        {
            max_retry_elapsed += SENSOR_UPDATE_MS;
            if (max_retry_elapsed >= SENSOR_INIT_RETRY_MS)
            {
                max17043_init();
                max_retry_elapsed = 0U;
            }
        }

        if (ina_ok)
        {
            if (bati >= BATTERY_CHARGE_THRESHOLD_A)
            {
                battery_state = 1;
            }
            else if (bati <= -BATTERY_CHARGE_THRESHOLD_A)
            {
                battery_state = -1;
            }
        }

        current_abs = abs_float(bati);

        if (max_ok && (batv_max > 0.1f))
        {
            final_batv = batv_max;
        }
        else if (ina_ok)
        {
            final_batv = batv_ina;
        }

        predict_valid = soc_current_is_reliable(ina_ok);
        battery_present = battery_present_infer(ina_ok, batv_ina, bati, max_ok, batv_max);
        if (battery_present)
        {
            battery_present_hold = RT_TRUE;
            battery_absent_streak = 0U;
        }
        else if (battery_present_hold)
        {
            if (battery_absent_streak < BATTERY_ABSENT_CONFIRM_COUNT)
            {
                battery_absent_streak++;
                battery_present = RT_TRUE;
            }
            else
            {
                battery_present_hold = RT_FALSE;
            }
        }

        if (battery_present &&
            max_ok &&
            g_max17043.soc_valid &&
            (soc >= 0.0f) &&
            (soc <= 100.0f) &&
            !((soc <= 1.0f) && (final_batv >= MAX17043_ZERO_SOC_REJECT_MV / 1000.0f)))
        {
            soc_anchor = clamp_soc_pct(soc);
            anchor_ok = RT_TRUE;
        }

        if (battery_present && (final_batv > 0.1f))
        {
            soc_ocv = clamp_soc_pct(estimate_soc_from_voltage(final_batv));
            if (soc_inited == RT_FALSE)
            {
                ocv_ok = RT_TRUE;
            }
            else if (current_abs <= SOC_OCV_MAX_CURRENT_A)
            {
                if (soc_current_is_idle(bati) ||
                    (predict_valid == RT_FALSE) ||
                    (!anchor_ok))
                {
                    ocv_ok = RT_TRUE;
                }
            }
        }

        if (ina_ok || max_ok)
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            pv_vin = g_monitor.data.vin;
            relay_batv = g_monitor.data.batv;

            if (battery_present && (final_batv > 0.1f))
            {
                g_monitor.data.batv = final_batv;
                relay_batv = final_batv;
            }
            else if (!battery_present)
            {
                g_monitor.data.batv = 0.0f;
                relay_batv = 0.0f;
            }

            if (battery_present && ina_ok)
            {
                g_monitor.data.bati = bati;
            }
            else if (!battery_present)
            {
                g_monitor.data.bati = 0.0f;
            }
            g_monitor.data.battery_state = battery_state;
            g_monitor.data.battery_present = battery_present ? 1U : 0U;

            if (battery_present && (soc_inited == RT_FALSE) && anchor_ok)
            {
                soc_est = clamp_soc_pct(soc_anchor);
                soc_public_pct = soc_est;
                soc_inited = RT_TRUE;
            }
            else if (battery_present && (soc_inited == RT_FALSE) && ocv_ok)
            {
                soc_est = clamp_soc_pct(soc_ocv);
                soc_public_pct = soc_est;
                soc_inited = RT_TRUE;
            }

            if (!battery_present)
            {
                soc_inited = RT_FALSE;
                soc_est = 0.0f;
                soc_public_pct = 0.0f;
            }
            else if (soc_inited)
            {
                float alpha;
                float predict_current = bati;

                if (abs_float(predict_current) < SOC_PREDICT_MIN_CURRENT_A)
                {
                    predict_current = 0.0f;
                }

                soc_pred = soc_est;
                if (predict_valid)
                {
                    soc_pred += (predict_current * dt_hour / BATTERY_CAPACITY_MAH) * 1000.0f * 100.0f;
                }

                soc_est = clamp_soc_pct(soc_pred);

                if (anchor_ok)
                {
                    alpha = (battery_state == 0) ? SOC_ANCHOR_BLEND_IDLE : SOC_ANCHOR_BLEND_ACTIVE;

                    if ((battery_state > 0) && (soc_anchor < (soc_est - SOC_ANCHOR_LAG_DELTA_PCT)))
                    {
                        alpha *= 0.25f;
                    }
                    else if ((battery_state < 0) && (soc_anchor > (soc_est + SOC_ANCHOR_LAG_DELTA_PCT)))
                    {
                        alpha *= 0.25f;
                    }

                    soc_est += alpha * (soc_anchor - soc_est);
                }

                if (ocv_ok)
                {
                    alpha = anchor_ok ? SOC_VOLTAGE_BLEND_IDLE : SOC_VOLTAGE_BLEND_ONLY;
                    soc_est += alpha * (soc_ocv - soc_est);
                }

                soc_est = clamp_soc_pct(soc_est);
            }

            if ((!battery_present) || (soc_inited == RT_FALSE))
            {
                soc_public_pct = 0.0f;
            }
            else
            {
                float public_alpha;

                if ((!anchor_ok) && (!predict_valid) && ocv_ok)
                {
                    public_alpha = SOC_OCV_RECOVERY_BLEND;
                }
                else
                {
                    public_alpha = (abs_float(soc_est - soc_public_pct) >= SOC_PUBLIC_FAST_DELTA_PCT) ?
                                   SOC_PUBLIC_BLEND_FAST : SOC_PUBLIC_BLEND;
                }

                soc_public_pct += public_alpha * (soc_est - soc_public_pct);
            }

            soc_public_pct = clamp_soc_pct(soc_public_pct);
            g_monitor.data.soc = soc_public_pct;
            rt_mutex_release(g_monitor.data_lock);
        }
        else if (g_monitor.data_lock != RT_NULL)
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            pv_vin = g_monitor.data.vin;
            relay_batv = g_monitor.data.batv;
            rt_mutex_release(g_monitor.data_lock);
        }

        relay_update(pv_vin, relay_batv);

#if INA226_DEBUG_PRINT
        if (ina_ok)
        {
            debug_counter += SENSOR_UPDATE_MS;
            if (debug_counter >= INA226_DEBUG_INTERVAL_MS)
            {
                char vb_text[16];
                char ib_text[16];

                debug_counter = 0U;
                format_float_text(vb_text, sizeof(vb_text), g_ina226_last_batv, 3, RT_FALSE, 'V');
                format_battery_current_text(ib_text, sizeof(ib_text), g_ina226_last_bati);
                rt_kprintf("ina226: shunt_raw=%d bus_raw=%u vb=%s ib=%s state=%d\r\n",
                           g_ina226_last_shunt_raw,
                           g_ina226_last_bus_raw,
                           vb_text,
                           ib_text,
                           battery_state);
            }
        }
        else
        {
            debug_counter = 0U;
        }
#endif

        rt_thread_mdelay(SENSOR_UPDATE_MS);
    }
}

static void g474_thread_entry(void *parameter)
{
    char frame[2048];
    rt_size_t used = 0;

    RT_UNUSED(parameter);

    if (g474_uart_init() != RT_EOK)
    {
        return;
    }

    rt_memset(frame, 0, sizeof(frame));

    {
        rt_tick_t iv_next_tick = rt_tick_get() + rt_tick_from_millisecond(IV_SCAN_INTERVAL_MS);

        while (1)
        {
            char ch;

            /* periodic I-V scan trigger */
            if (rt_tick_get() >= iv_next_tick)
            {
                iv_next_tick = rt_tick_get() + rt_tick_from_millisecond(IV_SCAN_INTERVAL_MS);
                g474_trigger_iv_scan();
            }

            if (rt_device_read(g_monitor.g474_uart, 0, &ch, 1) == 1)
        {
            if ((ch == '\r') || (ch == '\n'))
            {
                if (used > 0)
                {
                    frame[used] = '\0';
                    rt_kprintf("[G474] rx:%s\r\n", frame);
                    if (rt_strncmp(frame, "S,", 2) == 0)
                    {
                        solar_monitor_parse_g474_frame(frame);
                    }
                    else if (rt_strncmp(frame, "ASTART", 6) == 0)
                    {
                        solar_monitor_parse_iv_frame(frame);
                    }
                    used = 0;
                }
                continue;
            }

            if (used < (sizeof(frame) - 1))
            {
                frame[used++] = ch;
            }
            else
            {
                used = 0;
            }
        }
        else
        {
            rt_thread_mdelay(10);
        }
    }
    }
}

void solar_monitor_oled_update_once(void)
{
    solar_monitor_data_t snapshot;
    char fields[11][12];
    rt_bool_t link_state[2];
    const char *src_text;
    const char *max_text;

    if (g_monitor.data_lock == RT_NULL)
    {
        return;
    }

    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
    snapshot = g_monitor.data;
    rt_mutex_release(g_monitor.data_lock);

    if (snapshot.battery_present)
    {
        format_soc_text(fields[0], sizeof(fields[0]), snapshot.soc);
        format_float_text(fields[2], sizeof(fields[2]), snapshot.batv, 2, RT_FALSE, 'V');
        format_battery_current_text(fields[3], sizeof(fields[3]), snapshot.bati);
    }
    else
    {
        rt_snprintf(fields[0], sizeof(fields[0]), "--");
        rt_snprintf(fields[2], sizeof(fields[2]), "--");
        rt_snprintf(fields[3], sizeof(fields[3]), "--");
    }
    format_float_text(fields[1], sizeof(fields[1]), snapshot.temp, 0, RT_FALSE, '\0');
    format_float_text(fields[4], sizeof(fields[4]), snapshot.vin, 1, RT_FALSE, 'V');
    format_float_text(fields[5], sizeof(fields[5]), snapshot.iin, 2, RT_FALSE, 'A');
    format_float_text(fields[6], sizeof(fields[6]), snapshot.vout, 2, RT_FALSE, 'V');
    format_float_text(fields[7], sizeof(fields[7]), snapshot.iout, 2, RT_FALSE, 'A');
    rt_snprintf(fields[9], sizeof(fields[9]), "%+d", g_ina226_last_shunt_raw);
    if (snapshot.battery_present && (g_max17043.vcell_mv > 0))
    {
        format_float_text(fields[10], sizeof(fields[10]), (float)g_max17043.vcell_mv / 1000.0f, 2, RT_FALSE, 'V');
    }
    else
    {
        rt_snprintf(fields[10], sizeof(fields[10]), "ERR");
    }
    link_state[0] = snapshot.wifi_ready ? RT_TRUE : RT_FALSE;
    link_state[1] = snapshot.tcp_ready ? RT_TRUE : RT_FALSE;
    if (snapshot.power_source == 1U)
    {
        src_text = "PV";
    }
    else if (snapshot.power_source == 2U)
    {
        src_text = "OFF";
    }
    else
    {
        src_text = "BAT";
    }

    max_text = g_max17043.transport_ok ? "ON" : "ERR";

    if (g_oled_recovery_needed)
    {
        rt_kprintf("oled: attempting recovery...\n");

        soft_i2c_bus_recover();
        rt_thread_mdelay(50);

        if (app_i2c_init() == RT_EOK)
        {
            rt_thread_mdelay(100);
            oled_init();
        }

        g_oled_recovery_needed = RT_FALSE;
        oled_write_field(36, 1, 5, fields[0]);
        oled_write_field(96, 1, 3, src_text);
        oled_write_field(90, 2, 3, max_text);
        {
            char iv_text[4];
            if (g_cloud_cmd_rx)
                rt_snprintf(iv_text, sizeof(iv_text), "RX");
            else if (g_iv_recv_points > 0)
                rt_snprintf(iv_text, sizeof(iv_text), "OK");
            else if (g_uart1_diag == 2)
                rt_snprintf(iv_text, sizeof(iv_text), "D2");
            else if (g_uart1_diag == 1)
                rt_snprintf(iv_text, sizeof(iv_text), "D1");
            else
                rt_snprintf(iv_text, sizeof(iv_text), "D0");
            oled_write_field(90, 3, 3, iv_text);
        }
        oled_write_field(36, 4, 7, fields[2]);
        oled_write_field(90, 4, 3, link_state[0] ? "ON" : "OFF");
        oled_write_field(36, 5, 7, fields[3]);
        oled_write_field(90, 5, 3, link_state[1] ? "ON" : "OFF");
        oled_write_field(36, 6, 7, fields[10]);
        oled_write_field(78, 0, 8, fields[4]);
        oled_write_field(78, 6, 4, fields[1]);
    }
    else
    {
        oled_write_field(36, 1, 5, fields[0]);
        oled_write_field(96, 1, 3, src_text);
        oled_write_field(90, 2, 3, max_text);
        {
            char iv_text[4];
            if (g_cloud_cmd_rx)
                rt_snprintf(iv_text, sizeof(iv_text), "RX");
            else if (g_iv_recv_points > 0)
                rt_snprintf(iv_text, sizeof(iv_text), "OK");
            else if (g_uart1_diag == 2)
                rt_snprintf(iv_text, sizeof(iv_text), "D2");
            else if (g_uart1_diag == 1)
                rt_snprintf(iv_text, sizeof(iv_text), "D1");
            else
                rt_snprintf(iv_text, sizeof(iv_text), "D0");
            oled_write_field(90, 3, 3, iv_text);
        }
        oled_write_field(90, 4, 3, link_state[0] ? "ON" : "OFF");
        oled_write_field(36, 5, 7, fields[3]);
        oled_write_field(90, 5, 3, link_state[1] ? "ON" : "OFF");
        oled_write_field(36, 6, 7, fields[10]);
        oled_write_field(78, 0, 8, fields[4]);
        oled_write_field(78, 6, 4, fields[1]);
    }
}

static void oled_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    while (1)
    {
        solar_monitor_oled_update_once();
        rt_thread_mdelay(OLED_UPDATE_MS);
    }
}

static void net_thread_entry(void *parameter)
{
    RT_UNUSED(parameter);

    if (esp8266_uart_init() != RT_EOK)
    {
        return;
    }

    while (1)
    {
        solar_monitor_data_t snapshot;
        char payload[160];
        char fields[10][16];

        if (esp8266_connect_wifi() == RT_EOK)
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            g_monitor.data.wifi_ready = 1;
            rt_mutex_release(g_monitor.data_lock);
        }
        else
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            g_monitor.data.wifi_ready = 0;
            g_monitor.data.tcp_ready = 0;
            rt_mutex_release(g_monitor.data_lock);
            rt_thread_mdelay(3000);
            continue;
        }

        if (esp8266_connect_tcp() == RT_EOK)
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            g_monitor.data.tcp_ready = 1;
            rt_mutex_release(g_monitor.data_lock);
        }
        else
        {
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            g_monitor.data.tcp_ready = 0;
            rt_mutex_release(g_monitor.data_lock);
            rt_thread_mdelay(3000);
            continue;
        }

        while (1)
        {
            g_uart1_diag = 0;
            rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
            snapshot = g_monitor.data;
            rt_mutex_release(g_monitor.data_lock);

            format_float_text(fields[0], sizeof(fields[0]), snapshot.vin, 3, RT_FALSE, '\0');
            format_float_text(fields[1], sizeof(fields[1]), snapshot.vout, 3, RT_FALSE, '\0');
            format_float_text(fields[2], sizeof(fields[2]), snapshot.iin, 3, RT_FALSE, '\0');
            format_float_text(fields[3], sizeof(fields[3]), snapshot.iout, 3, RT_FALSE, '\0');
            rt_snprintf(fields[4], sizeof(fields[4]), "%d", 0);
            format_float_text(fields[5], sizeof(fields[5]), snapshot.temp, 1, RT_FALSE, '\0');
            format_float_text(fields[6], sizeof(fields[6]), snapshot.batv, 3, RT_FALSE, '\0');
            format_float_text(fields[7], sizeof(fields[7]), snapshot.bati, 3, RT_TRUE, '\0');
            rt_snprintf(fields[8], sizeof(fields[8]), "%ld", round_float_to_scaled(snapshot.soc, 1L));
            rt_snprintf(fields[9], sizeof(fields[9]), "%d", get_upload_state1(snapshot.bati));

            /* check if IV curve data is pending for upload */
            {
                rt_bool_t iv_pending = RT_FALSE;
                rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
                iv_pending = g_iv_upload_pending;
                rt_mutex_release(g_monitor.data_lock);

                if (iv_pending)
                {
                    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
                    if (esp8266_send_tcp_payload(g_iv_upload_buf) == RT_EOK)
                    {
                        g_iv_upload_pending = RT_FALSE;
                        rt_kprintf("[IV] uploaded to server\n");
                    }
                    rt_mutex_release(g_monitor.data_lock);
                }
            }

            rt_snprintf(payload,
                         sizeof(payload),
                         "S,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,0,T\r\n",
                         fields[0],
                         fields[1],
                         fields[2],
                         fields[3],
                         fields[4],
                         fields[5],
                         fields[6],
                         fields[7],
                         fields[8],
                         fields[9]);

            if (esp8266_send_tcp_payload(payload) != RT_EOK)
            {
                rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
                g_monitor.data.tcp_ready = 0;
                rt_mutex_release(g_monitor.data_lock);
                break;
            }

            /* poll UART1 for cloud commands during upload interval */
            {
                rt_tick_t end = rt_tick_get() + rt_tick_from_millisecond(TCP_UPLOAD_MS);
                while (rt_tick_get() < end)
                {
                    esp8266_poll_cloud_cmd();
                    rt_thread_mdelay(500);
                }
                esp8266_poll_cloud_cmd();
            }
        }

        esp8266_send_cmd("AT+CIPCLOSE", "OK", 2000);
        rt_thread_mdelay(2000);
    }
}

int solar_monitor_start(void)
{
    rt_thread_t thread;

    rt_memset(&g_monitor, 0, sizeof(g_monitor));

    g_monitor.data_lock = rt_mutex_create("mon", RT_IPC_FLAG_FIFO);
    if (g_monitor.data_lock == RT_NULL)
    {
        return -RT_ENOMEM;
    }

    solar_gpio_init();
    rt_thread_mdelay(300);
    if (oled_init() != RT_EOK)
    {
        rt_kprintf("oled: init failed\n");
    }
    if (ina226_init() != RT_EOK)
    {
        rt_kprintf("ina226: init failed\n");
    }
    if (max17043_init() != RT_EOK)
    {
        rt_kprintf("max17043: init failed\n");
    }

    thread = rt_thread_create("sensor",
                              sensor_thread_entry,
                              RT_NULL,
                              SENSOR_THREAD_STACK_SIZE,
                              SENSOR_THREAD_PRIORITY,
                              20);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }

    thread = rt_thread_create("oled",
                              oled_thread_entry,
                              RT_NULL,
                              OLED_THREAD_STACK_SIZE,
                              OLED_THREAD_PRIORITY,
                              20);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }

    thread = rt_thread_create("g474",
                              g474_thread_entry,
                              RT_NULL,
                              G474_THREAD_STACK_SIZE,
                              G474_THREAD_PRIORITY,
                              20);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }

    thread = rt_thread_create("wifi",
                              net_thread_entry,
                              RT_NULL,
                              WIFI_THREAD_STACK_SIZE,
                              WIFI_THREAD_PRIORITY,
                              20);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }

    return RT_EOK;
}

void solar_monitor_set_power_data(float vin,
                                  float vout,
                                  float iin,
                                  float iout,
                                  float temp)
{
    if (g_monitor.data_lock == RT_NULL)
    {
        return;
    }

    rt_mutex_take(g_monitor.data_lock, RT_WAITING_FOREVER);
    g_monitor.data.vin = vin;
    g_monitor.data.vout = vout;
    g_monitor.data.iin = iin;
    g_monitor.data.iout = iout;
    g_monitor.data.temp = temp;
    rt_mutex_release(g_monitor.data_lock);

    power_path_update(vin);
    relay_update(vin, g_ina226_last_batv);
}
