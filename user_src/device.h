#ifndef DEVICE_H
#define DEVICE_H

#define   MD_FL_VERSION                 1

#define MD_3_6V 0
#define MD_4_5V 1
#define MD_DEVICE_BATTERY_VOLTAGE MD_3_6V

#define MD_4G   0
#define MD_LORA 1
#define MD_NO_IOT 2
#define MD_PRODUCT_NAME MD_LORA //

// #define   MD_MODBUS            //modbus rs485 use irc interface,no sleep
// #define   MD_NO_LCD
#define     MD_IGNORE_ALL_ERR
#define     MD_USE_RTC_MODULE

#define MD_RADAR 1
#define MD_PRESS 2
#define MD_EXT_SCI_PERIPH_TYPE MD_RADAR

#define   MD_IOT_TCP               0
#define   MD_IOT_MQTT              1
#define   MD_IOT_PROTOCOL          MD_IOT_TCP

#define APP_PROTOCOL_ZHIAN 0
#define APP_PROTOCOL_SELF 1
#define APP_PROTOCOL_TYPE APP_PROTOCOL_SELF

#define PROTOCOL_VER_1 1
#define PROTOCOL_VER_2 2
#define PROTOCOL_CHENGAN_VER PROTOCOL_VER_1

#if (APP_PROTOCOL_TYPE == APP_PROTOCOL_ZHIAN || APP_PROTOCOL_TYPE == APP_PROTOCOL_CHENGAN)
#define MD_PUSH_DATA_TO_IP1
#else
#define MD_ALT_IP
#endif

#define MD_E2PROM_DRIVER_ERR (1 << 0)

#if (MD_PRODUCT_NAME == MD_LORA)
#define MD_LORA_MODULE_ERR (1 << 2)
#else
#define MD_LORA_MODULE_ERR (0 << 2)
#endif

#if defined(MD_USE_RTC_MODULE)
#define MD_RTC_MODULE_ERR (1 << 4)
#else
#define MD_RTC_MODULE_ERR (0 << 4)
#endif


#define MD_ALARM_PARAM_START_ADDR 0x0020 // 32
#define MD_SYSTEM_TIME_START_ADDR 0x0100 // 16
#define MD_DEVICE_ADDR_START_ADDR 0x0110 // 16
#define MD_DEVICE_COE_START_ADDR 0x0120  // 32
#define MD_TEMP_COMP_PARAM_START_ADDR 0x0140
#define MD_MODBUS_PARAM_START_ADDR 0x01f0 // 16

#define MD_REPORT_PARAM_START_ADDR 0x0200 // 16
#define MD_LBS_PARAM_START_ADDR 0x0210
#define MD_GPS_INFO_START_ADDR 0x0250
#define MD_ACCESS_PARAM_START_ADDR 0x0270

#define MD_LORA_PARAM_START_ADDR 0x02e0

#define MD_TIME_SEG_DATA_PARAM_START_ADDR 0x02f0
#define MD_TIME_SEG_DATA_START_ADDR 0x0300
#define MD_TIME_SEG_DATA_END_ADDR 0x0500

#define MD_MANUFACTURER_INFO_START_ADDR 0x0620
#define MD_DEVICE_INFO_START_ADDR 0x0640
#define MD_SENSOR_INFO_START_ADDR 0x0680
#define MD_RADAR_PARAM_START_ADDR 0x06c0

#define MD_MEMORY_TEST_START_ADDR 0x07e0 //

typedef struct
{

    int16_t temp[2];            //              T0  X_t0  Y_t0  Z_t0
    int32_t data_on_temp[2][3]; //   T1  X_t1  Y_t1  Z_t1
    union
    {
        uint8_t All;
        struct
        {
            uint8_t is_compensated : 1;

        } _bit;
    } sw;

    uint8_t cs;
} temp_comp_param_t;

typedef enum
{
    EM_PARAM_RADAR = 0,
    EM_PARAM_LORA,
    EM_PARAM_4G

    //....TODO.....
} param_type_t;

typedef struct
{
    uint8_t min;
    uint8_t hour;
    uint16_t u16Minute_Interval;
    uint8_t u8Hour_Interval;
    uint16_t disFactor;
    uint32_t triggerTimes;
    uint8_t cs;
} report_param_t;

typedef struct
{
    uint32_t bottom_area_fixed3dot_m2; // m^2
    uint32_t sample_interval_s;          // s
    uint32_t mounting_liquid_height_fix3dot_m;
    uint32_t mounting_height_fix3dot_m;
    uint16_t cal_param_mm;
    uint8_t height_display_type; // 0,empty height  !0,liquid height
    uint8_t cs;
} radar_param_t;

typedef struct
{
    char ip[25];
    uint16_t port;
    char ip1[25];
    uint16_t port1;
    uint8_t cs;
} access_param_t;



 typedef struct iot_param_t
 {
    char productID[20];
    char tenantID[20];
    char token[68];
    char deviceID[36];
    uint8_t cs;
}iot_param_t;

typedef struct
{
    char token[20];
    char domain[32];
    uint8_t cs;
} lbs_param_t;

typedef struct gps_param_t
{
    union
    {
        uint8_t All;
        struct
        {
            uint8_t isLocSuc : 1;
            uint8_t isActive : 1;
        } _bit;
    } sw;
    uint8_t sel;//0 :none 1:gps 2:lbs
    int32_t glng;
    int32_t glat;
    uint8_t loc_times;
    uint8_t cs;
} gps_param_t;

typedef struct
{
    union
    {
        uint16_t All;
        struct
        {
            uint8_t high_temp_alarm_en : 1;
            uint8_t low_temp_alarm_en : 1;
            uint8_t high_press_alarm_en : 1;
            uint8_t low_press_alarm_en : 1;
        } _bit;
    } sw;
    int32_t press_high_upper;
    int32_t press_high_lower;
    int32_t press_low_upper;
    int32_t press_low_lower;
    uint8_t unit;
    int16_t temp_high;
    int16_t temp_low;

    uint8_t cs;
} alarm_param_t;

typedef struct
{
    rtc_counter_value_t time;
    unsigned char cs;
} system_time_t;

typedef struct
{
    uint8_t addr[7];
    uint8_t cs;
} device_addr_t;

typedef struct
{
    uint16_t store_addr;
    uint16_t nums;
    uint8_t lastSampleTime[7];
    uint8_t cs;
} TimeSegData_t;

typedef struct
{
    char name[25];
    uint8_t cs;
} manufacturer_info_t;

typedef struct
{
    char type[25];
    char id[25];
    uint8_t cs;
} device_info_t;

typedef struct
{
    char id[25];
    uint8_t cs;
} sensor_info_t;

typedef struct
{
    uint16_t press;
    uint16_t temp;
    uint16_t high;
    uint16_t current;
    int32_t press_zero_threshold;
    uint8_t cs;
} coe_threshold_param_t;

typedef union device_comps_sw_t
{
    uint32_t All;
    struct
    {
        uint8_t e2prom_driver_err : 1;
        uint8_t cs123x_driver_err : 1;
        uint8_t lora_module_err : 1;
        uint8_t inclino_driver_err : 1;
        uint8_t rtc_module_err : 1;
        uint8_t pcf857x_driver_err : 1;
        uint8_t ad54x0_driver_err : 1;
        uint8_t res : 1;

        uint8_t temp_adc_stb : 1;
        uint8_t isPressNoConnect : 1;
        uint8_t isPLowRealseTriggered : 1;
        uint8_t isPLowLessTriggered : 1;
        uint8_t isPHighRealseTriggered : 1;
        uint8_t isPHighOverTriggered : 1;
        uint8_t over_range : 1;
        uint8_t high_over_range : 1;

        uint8_t adc_busy : 1;
        uint8_t adc_stb : 1;
        uint8_t is_self_test_completed : 1;
        uint8_t batt_status : 1;
        uint8_t is_initialized : 1;
        uint8_t isOnline : 1;

        uint8_t isTempNoConnect : 1;
        uint8_t isTHighOverTriggered : 1;
        uint8_t isTHighRealseTriggered : 1;
        uint8_t isTLowLessTriggered : 1;
        uint8_t isTLowRealseTriggered : 1;
        uint8_t isExtPowerConnected : 1;
        uint8_t is_battery_blunting : 1;
    } _bit;
} device_comps_sw_t;

typedef struct buzzer_t
{
    union
    {
        uint8_t All;
        struct
        {
            uint8_t on : 1;
            uint8_t running : 1;
        } _bit;
    } sw;
    int16_t timer_50ms;
    void (*start)(int on_timer_50ms);
    void (*stop)(void);
} buzzer_t;

typedef struct _DEVICE_COMPONENTS
{
    char *desc;
    struct _DEVICE_COMPONENTS *const this;
    device_comps_sw_t sw;
    uint32_t tick_cnt;
    uint8_t battery_voltage;

    int32_t ad3_convert_result[2];
    uint16_t ad3_pos;
    int16_t ntc_temp;
    int16_t current_temp;
    temp_comp_param_t temp_comp_param;

    coe_threshold_param_t coe_threshold_param;
    int (*save_coe_threshold_param)(void const *, int);
    gps_param_t gps;
    int (*save_gps_param)(void const *, int);
    manufacturer_info_t manufacturer_info;
    int (*save_manufacturer_info)(void const *, int);
    device_info_t device_info;
    int (*save_device_info)(void const *, int);
    sensor_info_t sensor_info;
    int (*save_sensor_info)(void const *, int);

    buzzer_t buzzer;
    report_param_t report_param;
    int (*save_report_param)(void const *, int);
    access_param_t access_param;
    int (*save_access_param)(void const *, int);
    alarm_param_t alarm_param;
    int (*save_alarm_param)(void const *, int);
    
    iot_param_t iot_param;
    //int16_t (*save_iot_param)(void const * , int16_t);

    device_addr_t device_addr;
    int (*save_device_addr)(void const *, int);
    TimeSegData_t TimeSegData;
    system_time_t system_time;
    int (*save_system_time)(void const *, int);

    param_type_t param_type;
    radar_param_t radar_param;
    int (*save_radar_param)(void const *, int);

    lbs_param_t lbs_param;
    int (*save_lbs_param)(void const *, int);

    uint16_t report_minute_interval_timer;
    int _0_5s_timr_acc;
    int battery_blunt_time_s;
    int (*get_gps_info_from_net)(char const *loc);

    void (*const net_power_off_call_back)(void);
    void (*const _0_5s_task_handle)(void);
    void (*const _50ms_task_handle)(void);
    void (*const task_handle)(void); // point to device_comps_task_handle

} device_comps_t;
extern device_comps_t device_comps;
#endif
