#include "r_cg_macrodriver.h"
#include "r_cg_userdefine.h"
#include "base_types.h"
#include "r_cg_sau.h"
#include "r_cg_wdt.h"
#include "r_cg_rtc.h"
#include "r_cg_adc.h"
#include "r_cg_tau.h"
#include "r_cg_pclbuz.h"

#include "device.h"
#include "system.h"
#include "net.h"
#include "protocol.h"
#include "hum.h"
#include "elora.h"
#include "irc.h"
#include "24cxx.h"
#include "stdlib.h"
#include "stdio.h"
#include "string.h"
//#include "cs123x.h"
#include "sci_master.h"


#define MD_SET_MCU_REF_CTL_ON       P1_bit.no6 = 1
#define MD_SET_MCU_REF_CTL_OFF      P1_bit.no6 = 0

#define MD_BAT_BLUNT_CTL_ON         P0_bit.no1 = 1
#define MD_BAT_BLUNT_CTL_OFF        P0_bit.no1 = 0

#define MD_SET_BAT_CTL_ON           P4_bit.no4 = 1
#define MD_SET_BAT_CTL_OFF          P4_bit.no4 = 0

#define MD_EXT_POWER_CONNECT_DETECT_PIN P13_bit.no0
/////////////////////////////////////////get temperature////////////////////////////////////
/////////////////////////////////////////get temperature////////////////////////////////////

static const long ntc_temp_res_tab[] =
    {
// 583542,  554647, 526968,  500480, 475159, 450974, 427897, 405892, 384927,  364967, //-55...-46
#define MD_NTC_LOWEST_TEMP (-450)
    345975,  327915, 310751,  294448, 278969, 264279, 250344, 237130, 224603,  212733, //-45...-36
    201487,  190836, 180750,  171201, 162163, 153610, 145516, 137858, 130614,  123761,//-35....-26
    117280,  111149, 105351,  99867 , 94681,   89776,  85137,  80750,  76600,   72676,  // -25 .........-16
    68963 ,  65451 ,  62129,  58986 , 56012,   53198,  50539,  48013,  45627,   43368,   // -15.......... -6
    41229 ,  39204 ,  37285,  35468 , 33747,   32116,  30570,  29105,  27716,   26399,   // -5............4
    25150 ,  23965 ,  22842,  21776 , 20764,   19783,  18892,  18026,  17204,   16423,   //  5.......... 14
    15681 ,  14976 ,  14306,  13669 , 13063,   12487,  11939,  11418,  10921,   10449,    //  15...........24
    10000 ,  9571  ,   9164,  8775  ,  8405,   8052 ,  7716,    7396,   7090,    6798,     // 25...........34
    6520  ,   6255 ,   6002,  5760  ,  5529,    5309,  5098,    4897,   4704,    4521,     //  35..........44
    4345  ,   4177 ,   4016,  3863  ,  3716,    3588,  3440,    3311,   3188,    3069,    // 45...........54
    2956  ,   2848 ,   2744,  2644  ,  2548,    2457,  2369,    2284,   2204,    2126,2051, //  55..........65
    1980  ,    1911,   1845,  1782  ,  1721,    1663,  1606,    1552,   1500, 1450,  //66-75
#define MD_NTC_HIGHEST_TEMP (750)
        // 1402  ,    1356,   1312,  1269  ,  1228,    1188,  1150,    1113,   1078, 1044,  //76-85
        // 1011  ,     979,    948,  919   ,   891,     863,   837,     811,    787,  763,   //86-95
        // 740   ,     718,    697,  676   ,   657,     637,   619,     601,    584,  567,   //96-105
        // 551   ,     535,    520,  505   ,   491,     477,   464,     451,    439,  427,   //106-115
        // 415   ,     404,    393,  383   ,   373,     363,   353,     344,    335,  326   //116-125

};

// static const int pt100_temp_res_tab[]=
// {

//     7633 ,7673 ,7713 ,7752 ,7792 ,7832 ,7872 ,7911 ,7951 ,7991, //-60....-51
// //    8031 ,8070 ,8110 ,8150 ,8189 ,8229 ,8269 ,8308 ,8348 ,8388,
// //    8427 ,8467 ,8506 ,8546 ,8585 ,8625 ,8664 ,8704 ,8743 ,8783,
// //    8822 ,8862 ,8901 ,8940 ,8980 ,9019 ,9059 ,9093 ,9137 ,9177,
// //    9216 ,9255 ,9295 ,9334 ,9373 ,9412 ,9452 ,9491 ,9530 ,9569,
// //    9609 ,9648 ,9687 ,9726 ,9765 ,9804 ,9844 ,9883 ,9922 ,9961,//-10....-1
// //
// //    10000,10039,10078,10117,10156,10195,10234,10273,10312,10351,//0......9
// //    10390,10429,10468,10507,10546,10585,10624,10663,10702,10740,
// //    10779,10818,10875,10896,10935,10973,11012,11051,11090,11128,
// //    11167,11206,11245,11283,11322,11361,11499,11438,11477,11515,
// //    11554,11593,11631,11670,11708,11747,11785,11824,11862,11901,
// //    11940,11978,12016,12055,12093,12132,12170,12209,12247,12286,
// //    12324,12362,12401,12439,12477,12516,12554,12592,12631,12669,
// //    12707,12745,12784,12822,12860,12898,12937,12975,13013,13051,
// //    13089,13127,13166,13204,13242,13280,13318,13356,13394,13432,
// //    13470,13508,13546,13584,13622,13660,13698,13736,13774,13812,
// //    13850,13888,13926,13964,14002,14039,14077,14115,14153,14191,
// //    14229,14266,14304,14342,14380,14417,14455,14493,14531,14568,
// //    14606,14644,14681,14719,14757,14794,14832,14870,14907,14945,
// //    14982,15020,15057,15095,15133,15170,15208,15245,15283,15320,
// //    15358,15395,15432,15470,1MD_NTC_LOW_TEMP7,15545,15582,15619,15657,15694,
// //    15731,15769,15806,15843,15881,15918,15955,15993,16030,16067,
// //    16104,16142,16179,16216,16253,16290,16327,16365,16402,16439,
// //    16476,16513,16MD_NTC_LOW_TEMP,16587,16624,16661,16698,16735,16772,16809,
// //    16846,16883,16920,16957,16994,17031,17068,17105,17142,17179,
// //    17216,17253,17290,17326,17363,17400,17437,17474,17510,17547,
// //    17584,17621,17657,17694,17731,17768,17804,17841,17878,17914,
// //    17951,17988,18024,18061,18097,18134,18171,18207,18244,18280,
// //    18317,18353,18390,18426,18463,18499,18536,18572,18609,18645,
// //    18632,18718,18754,18791,18827,18863,18900,18936,18972,19009,
// //    19045,19081,19118,19154,19190,19226,19263,19299,19335,19371,
// //    19407,19444,19480,19516,19552,19588,19624,19660,19696,19733,
// //    19769,19805,19841,19877,19913,19949,19985,20021,20057,20093,
// //    20129,20165,20201,20236,20272,20308,20344,20380,20416,20452,
// //    20488,20523,20559,20595,20631,20667,20702,20738,20774,20810,
// //    20845,20881,20917,20952,20988,21024,21059,21095,21131,21166,
// //    21202,21237,21273,21309,21344,21380,21415,21451,21486,21522,
// //    21557,21593,21628,21664,21799,21735,21770,21805,21841,21876,
// //    21912,21947,21982,22018,22053,22088,22124,22159,22194,22229,
// //    22265,22300,22335,22370,22406,22441,22476,22511,22546,22581,
// //    22617,22652,22687,22722,22757,22792,22827,22862,22897,22932,
// //    22962,23002,23042,23082,23122,23162,23202,23242,23282,23322,
// //    23317,23352,23387,23422,23456,23491,23526,23561,23596,23631,
// //    23665,23700,23735,23770,23804,23839,23874,23909,23945,23978,
// //    24013,24047,24082,24117,24151,24186,24220,24255,24290,24324,
// //    24359,24393,24428,24462,24497,24531,24566,24600,24635,24669,
// //    24704,24738,24773,24807,24841,24876,24910,24945,24979,25013,
// //    25048,25082,25116,25150,25185,25219,25253,25255,25322,25356,
// //    25390,25424,25459,25493,25527,25561,25595,25629,25664,25698,
// //    25732,25766,25800,25834,25868,25902,25936,25970,26004,26038,
// //    26072,26106,26140,26174,26208,26242,26276,26310,26343,26377,
// //    26411,26445,26479,26513,26547,26580,26614,26648,26682,26715,
// //    26749,26783,26817,26850,26884,26918,26951,26985,27019,27052,
// //    27086,27120,27153,27187,27220,27254,27288,27321,27355,27388,
// //    27422,27455,27489,27522,27556,27589,27623,27656,27689,27723,
// //    27756,27790,27823,27856,27890,27923,27956,27990,28023,28056,
// //    28090,28123,28156,28189,28223,28256,28289,28322,28355,28389,
// //    28422,28455,28488,28521,28554,28587,28621,28654,28687,28720,
// //    28753,28786,28819,28852,28885,28918,28951,28984,29017,29050,
// //    29083,29116,29149,29181,29214,29247,29280,29313,29346,29379,
// //    29411,29444,29477,29510,29543,29575,29608,29641,29674,29706,
// //    29739,29772,29804,29837,29870,29902,29935,29968,30000,30033,
// //    30065,30098,30131,30163,30196,30228,30261,30293,30326,30358,
// //    30391,30423,30456,30488,30520,30553,30585,30618,30650,30682,
// //    30715,30747,30779,30812,30844,30876,30909,30941,30973,31005,
// //    31038,31070,31102,31134,31167,31199,31231,31263,31295,31327  //590...599

// };

// static const int TC_coldend_temp_tab[]={-500,-400,-300,-200,-100,0,100,200,300,400,500,600,700};
// static const unsigned int TC_temp_res_tab[]=                             // base +2000uV
// {
//     11   ,474  ,844	 ,1223 ,1609 ,2000 ,                          //-50 -40      -10    0
// //    2396 ,2798 ,3203 ,3611 ,4023 ,4436 ,4851 ,5266 ,5681 ,6096 ,   //10  20 30....      100
// //    6509 ,6919 ,7328 ,7734 ,8138 ,8540 ,8940 ,9340 ,9739 ,10138,
// //    10538,10939,11342,11747,12153,12561,12970,13382,13794,14208,
// //    14623,15039,15456,15874,16293,16712,17132,17553,17975,18397,
// //    18819,19243,19666,20091,20515,20940,21366,21792,22218,22644,
// //    23070,23497,23923,24350,24776,25202,25628,26054,26480,26905,
// //    27330,27754,28178,28602,29024,29447,29868,30289,30709,31129,
// //    31547,31965,32382,32798,33213,33627,34041,34453,34864,35275,
// //    35684,36093,36501,36907,37313,37717,38121,38523,38925,39325,
// //    39725,40124,40521,40918,41313,41708,42101,42493,42885,43275,
// //    43664,44053,44440,44826,45211,45595,45977,46359,46739,47118,
// //    47496,47873,48248,48622,48995,49366,49736,50105,50472,50838,
// //    51202,51565,51926,52285,52643,53000,53355,53708,54060,54410 //1210 1220...            1300
// };

static uint8_t Check_Sum_5A(const void *Data, uint8_t Len)
{
    uint8_t Sum = 0x5A;
    uint8_t i = 0;
    uint8_t *data = (uint8_t *)Data;
    for (i = 0; i < Len; i++)
    {
        Sum += data[i];
    }
    return Sum;
}

static void delay_us(int t)
{
    while (t > 0)
    {
        NOP();
        NOP();
        t--;
    }
}

int read_system_time(void *buf, int len)
{
    return _24cxx_comps.read(MD_SYSTEM_TIME_START_ADDR, buf, len);
}

int save_system_time(void const *buf, int len)
{
    system_time_t *p = (system_time_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_SYSTEM_TIME_START_ADDR, buf, len);
}

static int read_coe_threshold_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_DEVICE_COE_START_ADDR, buf, len);
}

int save_coe_threshold_param(void const *buf, int len)
{
    coe_threshold_param_t *p = (coe_threshold_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_DEVICE_COE_START_ADDR, buf, len);
}

static int read_gps_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_GPS_INFO_START_ADDR, buf, len);
}

static int save_gps_param(void const *buf, int len)
{
    gps_param_t *p = (gps_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_GPS_INFO_START_ADDR, buf, len);
}

static int read_manufacturer_info(void *buf, int len)
{
    return _24cxx_comps.read(MD_MANUFACTURER_INFO_START_ADDR, buf, len);
}

static int save_manufacturer_info(void const *buf, int len)
{
    manufacturer_info_t *p = (manufacturer_info_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_MANUFACTURER_INFO_START_ADDR, buf, len);
}

static int read_device_info(void *buf, int len)
{
    return _24cxx_comps.read(MD_DEVICE_INFO_START_ADDR, buf, len);
}

static int save_device_info(void const *buf, int len)
{
    device_info_t *p = (device_info_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_DEVICE_INFO_START_ADDR, buf, len);
}

static int read_sensor_info(void *buf, int len)
{
    return _24cxx_comps.read(MD_SENSOR_INFO_START_ADDR, buf, len);
}

static int save_sensor_info(void const *buf, int len)
{
    sensor_info_t *p = (sensor_info_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_SENSOR_INFO_START_ADDR, buf, len);
}

int read_radar_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_RADAR_PARAM_START_ADDR, buf, len);
}

int save_radar_param(void const *buf, int len)
{
    radar_param_t *p = (radar_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_RADAR_PARAM_START_ADDR, buf, len);
}

int read_lbs_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_LBS_PARAM_START_ADDR, buf, len);
}

int save_lbs_param(void const *buf, int len)
{
    lbs_param_t *p = (lbs_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_LBS_PARAM_START_ADDR, buf, len);
}

int read_report_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_REPORT_PARAM_START_ADDR, buf, len);
}
int save_report_param(void const *buf, int len)
{
    report_param_t *p = (report_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_REPORT_PARAM_START_ADDR, buf, len);
}

int read_access_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_ACCESS_PARAM_START_ADDR, buf, len);
}
int save_access_param(void const *buf, int len)
{
    access_param_t *p = (access_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_ACCESS_PARAM_START_ADDR, buf, len);
}

int read_alarm_param(void *buf, int len)
{
    return _24cxx_comps.read(MD_ALARM_PARAM_START_ADDR, buf, len);
}

int save_alarm_param(void const *buf, int len)
{
    alarm_param_t *p = (alarm_param_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_ALARM_PARAM_START_ADDR, buf, len);
}

int read_device_addr(void *buf, int len)
{
    return _24cxx_comps.read(MD_DEVICE_ADDR_START_ADDR, buf, len);
}

int save_device_addr(void const *buf, int len)
{
    device_addr_t *p = (device_addr_t *)buf;
    p->cs = Check_Sum_5A(buf, &p->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_DEVICE_ADDR_START_ADDR, buf, len);
}

static void start_buzzer(int on_timer_50ms)
{
    device_comps.buzzer.timer_50ms = on_timer_50ms;
    device_comps.buzzer.sw._bit.on = 1;
    device_comps.buzzer.sw._bit.running = 1;
}

static void stop_buzzer(void)
{
    P0 &= 0xFBU;
    PM0 |= ~0xFBU;
    R_PCLBUZ0_Stop();
}

static void sample_and_store_ad3_adc_result(void)
{
    uint16_t   adc;
    MD_SET_MCU_REF_CTL_ON;//
    delay_us(2);
    ADS = _01_AD_INPUT_CHANNEL_1;
    R_ADC_Set_OperationOn();
    delay_us(2);
    device_comps.sw._bit.adc_busy=1;
    R_ADC_Start();
    while(device_comps.sw._bit.adc_busy);
    R_ADC_Get_Result(&adc);
    device_comps.ad3_convert_result[device_comps.ad3_pos++]=adc;
    device_comps.ad3_pos%=sizeof(device_comps.ad3_convert_result)/sizeof(device_comps.ad3_convert_result[0]);
    MD_SET_MCU_REF_CTL_OFF;
    R_ADC_Set_OperationOff();
}
static uint8_t get_battery_voltage(void)
{
    unsigned int adc;
    uint8_t battery_voltage;
    MD_SET_BAT_CTL_ON;
    delay_us(30);
    ADCE = 0;
    delay_us(2);
    ADM2 |= 0x80;  // switch internal vref
    ADM2 &= ~0x40; // 1.45V
    ADS = _10_AD_INPUT_CHANNEL_16;
    delay_us(10);
    ADCE = 1;
    delay_us(2);

    device_comps.sw._bit.adc_busy = 1;
    R_ADC_Start();
    while (device_comps.sw._bit.adc_busy)
        ;
    R_ADC_Get_Result((uint16_t *)&adc);
    MD_SET_BAT_CTL_OFF;
    ADCE = 0;

    ADCE = 0; // switch extern vref
    delay_us(2);
    ADM2 &= ~0x80;
    ADM2 |= 0x40;
    delay_us(2);
#if (MD_DEVICE_BATTERY_VOLTAGE == MD_3_6V)
    battery_voltage = (unsigned long)435 * adc / 10230; // 0.1V  20k 10k
#elif (MD_DEVICE_BATTERY_VOLTAGE == MD_4_5V)
    battery_voltage = (unsigned long)580 * adc / 10230; // 0.1V  30k 10k
#endif
    hum_comps.dis_oper_mark._bit.refresh_batt_symbol = 1;
    return battery_voltage;
}

/////start ntc temp

static int32_t get_average(int32_t *ad, int len)
{
    uint8_t i = 0;
    int32_t average = 0;
    if (!len)
    {
        return 0;
    }
    for (i = 0; i < len; i++)
    {
        average += ad[i];
    }
    average = average * 10 / len;
    return average;
}

static int32_t calc_ntc_value(void)
{
    int32_t r_std = 10000;
    int32_t ad3_average = get_average(device_comps.ad3_convert_result, sizeof(device_comps.ad3_convert_result) / sizeof(device_comps.ad3_convert_result[0]));
    int32_t ntc_value = (r_std * ad3_average) / (10231 - ad3_average);
    return ntc_value;
}

static int16_t calc_ntc_temp(void)
{
    int32_t Tem;
    int32_t LowRValue;
    int32_t HighRValue;
    int32_t Tem0;
    int16_t i;
    int16_t cBottom, cTop;
    int16_t limit = sizeof(ntc_temp_res_tab) / sizeof(ntc_temp_res_tab[0]) - 1;
    int32_t ntc_value = calc_ntc_value();
    if (ntc_value > ntc_temp_res_tab[0]) // ??????????????????????????
    {
        return MD_NTC_LOWEST_TEMP;
    }
    if (ntc_value < ntc_temp_res_tab[limit]) // ????????????????????????????? ??
    {
        return MD_NTC_HIGHEST_TEMP;
    }
    cBottom = 0;
    cTop = limit;
    for (i = limit / 2; (cTop - cBottom) != 1;) // 2???????
    {
        if (ntc_value > ntc_temp_res_tab[i])
        {
            cTop = i;
            i = (cTop + cBottom) / 2;
        }
        else if (ntc_value < ntc_temp_res_tab[i])
        {
            cBottom = i;
            i = (cTop + cBottom) / 2;
        }
        else
        {
            Tem0 = i * 10 + MD_NTC_LOWEST_TEMP;
            Tem = Tem0;
            goto ret;
        }
    }
    Tem0 = i * 10 + MD_NTC_LOWEST_TEMP;
    LowRValue = ntc_temp_res_tab[cBottom];
    HighRValue = ntc_temp_res_tab[cTop];
    Tem = (((ntc_value - LowRValue) * 10) / (HighRValue - LowRValue)) + Tem0; // ???????5???h???g?
ret:
    Tem = Tem * (device_comps.coe_threshold_param.temp / 10000.);
    if (Tem > MD_NTC_HIGHEST_TEMP)
    {
        Tem = MD_NTC_HIGHEST_TEMP;
    }
    return Tem;
}

static int get_gps_info_from_net(char const *loc)
{
    char *endptr;
    long glat;
    long glng;

    glat = strtol(loc, &endptr, 10) * 100000;
    if (glat < 0)
    {
        glat = glat + (-strtol(endptr + 1, &endptr, 10));
    }
    else
    {
        glat = glat + strtol(endptr + 1, &endptr, 10);
    }

    glng = strtol(endptr + 1, &endptr, 10) * 100000;
    if (glng < 0)
    {
        glng = glng + (-strtol(endptr + 1, &endptr, 10));
    }
    else
    {
        glng = glng + strtol(endptr + 1, &endptr, 10);
    }
    if (glat == 0 && glng == 0)
    {
        return 1;
    }
    device_comps.gps.loc_times++;
    if (device_comps.gps.loc_times < 2)
    {
        return 1;
    }
    device_comps.gps.glat = glat;
    device_comps.gps.glng = glng;
    device_comps.gps.cs = Check_Sum_5A(&device_comps.gps, &device_comps.gps.cs - (unsigned char *)&device_comps.gps);
    save_gps_param(&device_comps.gps, sizeof(device_comps.gps));
    device_comps.gps.loc_times = 0;
    return 0;
}

static uint8_t device_comps_self_test(void)
{
    /**************START E2PROM TEST********************/
    if (device_comps.sw._bit.e2prom_driver_err)
    {
        char msg[32] = ""; // ep2rom low 32bytes use test
        _24cxx_comps.write(MD_MEMORY_TEST_START_ADDR, "this is a e2prom driver test", strlen("this is a e2prom driver test"));
        _24cxx_comps.read(MD_MEMORY_TEST_START_ADDR, msg, strlen("this is a e2prom driver test"));
        if (!strcmp(msg, "this is a e2prom driver test"))
        {
            device_comps.sw._bit.e2prom_driver_err = 0;
        }
        else
        {
            device_comps.sw._bit.e2prom_driver_err = 1;
        }
    }

    if (device_comps.sw._bit.lora_module_err)
    {
        if (lora_comps.sw._bit.is_update_param_to_module_success)
        {
            device_comps.sw._bit.lora_module_err = 0;
        }
    }

    if (device_comps.sw._bit.rtc_module_err)
    {
        if (systemComps.sw._bit.is_xt1_running)
        {
            device_comps.sw._bit.rtc_module_err = 0;
        }
    }

    if (!(device_comps.sw.All & 0x00ff))
    {
        return 0;
    }
    else
    {
        return 1;
    }
}

static void read_all_param(void)
{
    if (!device_comps.sw._bit.e2prom_driver_err)
    {
        if (!read_system_time(&device_comps.system_time, sizeof(device_comps.system_time)))
        {
            if (device_comps.system_time.cs != Check_Sum_5A(&device_comps.system_time, &device_comps.system_time.cs - (unsigned char *)&device_comps.system_time))
            {
                device_comps.system_time.time.year = 0x23;
                device_comps.system_time.time.month = 1;
                device_comps.system_time.time.day = 1;
                device_comps.system_time.time.hour = 0;
                device_comps.system_time.time.min = 0;
                device_comps.system_time.time.sec = 0;
            }
            R_RTC_Set_CounterValue(device_comps.system_time.time);
        }

        if (!read_radar_param(&device_comps.radar_param, sizeof(device_comps.radar_param)))
        {
            if (device_comps.radar_param.cs != Check_Sum_5A(&device_comps.radar_param, &device_comps.radar_param.cs - (unsigned char *)&device_comps.radar_param))
            {
                device_comps.radar_param.sample_interval_s = 3600;
                memset(&device_comps.radar_param, 0, sizeof(device_comps.radar_param));
                device_comps.radar_param.mounting_height_fix3dot_m = 10000;
            }
            sci_comps.send_msg(SCI_FSM_RADAR_SET_MOUNTING_HEIGHT,0,device_comps.radar_param.mounting_height_fix3dot_m);
        }

        if (!read_lbs_param(&device_comps.lbs_param, sizeof(device_comps.lbs_param)))
        {
            if (device_comps.lbs_param.cs != Check_Sum_5A(&device_comps.lbs_param, &device_comps.lbs_param.cs - (unsigned char *)&device_comps.lbs_param))
            {
                strcpy((char *)&device_comps.lbs_param.token, "35639zB6uQknU05I");
                strcpy((char *)&device_comps.lbs_param.domain, "www.queclocator.com:80");
            }
        }

        if (!read_coe_threshold_param(&device_comps.coe_threshold_param, sizeof(device_comps.coe_threshold_param)))
        {
            if (device_comps.coe_threshold_param.cs != Check_Sum_5A(&device_comps.coe_threshold_param, &device_comps.coe_threshold_param.cs - (unsigned char *)&device_comps.coe_threshold_param))
            {
                device_comps.coe_threshold_param.press = 10000;
                device_comps.coe_threshold_param.temp = 10000;
                device_comps.coe_threshold_param.high = 10000;
                device_comps.coe_threshold_param.current = 10000;
                device_comps.coe_threshold_param.press_zero_threshold = 0;
            }
        }
        if (!read_alarm_param(&device_comps.alarm_param, sizeof(device_comps.alarm_param)))
        {
            if (device_comps.alarm_param.cs != Check_Sum_5A(&device_comps.alarm_param, &device_comps.alarm_param.cs - (unsigned char *)&device_comps.alarm_param))
            {
                memset(&device_comps.alarm_param, 0, sizeof(device_comps.alarm_param));
            }
        }

        if (!read_report_param(&device_comps.report_param, sizeof(device_comps.report_param)))
        {
            if (device_comps.report_param.cs != Check_Sum_5A(&device_comps.report_param, &device_comps.report_param.cs - (unsigned char *)&device_comps.report_param))
            {
                memset(&device_comps.report_param, 0, sizeof(device_comps.report_param));
            }
        }

        if (!read_device_addr(&device_comps.device_addr, sizeof(device_comps.device_addr)))
        {
            if (device_comps.device_addr.cs != Check_Sum_5A(&device_comps.device_addr, &device_comps.device_addr.cs - (unsigned char *)&device_comps.device_addr))
            {
                const device_addr_t device_addr = {0x61, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00};
                device_comps.device_addr = device_addr;
            }
        }

        if (!read_access_param(&device_comps.access_param, sizeof(device_comps.access_param)))
        {
            if (device_comps.access_param.cs != Check_Sum_5A(&device_comps.access_param, &device_comps.access_param.cs - (unsigned char *)&device_comps.access_param))
            {
                memset(&device_comps.access_param, 0, sizeof(device_comps.access_param));
            }
        }
        if (!read_gps_param(&device_comps.gps, sizeof(device_comps.gps)))
        {
            if (device_comps.gps.cs != Check_Sum_5A(&device_comps.gps, &device_comps.gps.cs - (unsigned char *)&device_comps.gps))
            {
                memset(&device_comps.gps, 0, sizeof(device_comps.gps));
            }
        }
        if (!read_manufacturer_info(&device_comps.manufacturer_info, sizeof(device_comps.manufacturer_info)))
        {
            if (device_comps.manufacturer_info.cs != Check_Sum_5A(&device_comps.manufacturer_info, &device_comps.manufacturer_info.cs - (unsigned char *)&device_comps.manufacturer_info))
            {
                memset(&device_comps.manufacturer_info, 0, sizeof(device_comps.manufacturer_info));
            }
        }
        if (!read_device_info(&device_comps.device_info, sizeof(device_comps.device_info)))
        {
            if (device_comps.device_info.cs != Check_Sum_5A(&device_comps.device_info, &device_comps.device_info.cs - (unsigned char *)&device_comps.device_info))
            {
                memset(&device_comps.device_info, 0, sizeof(device_comps.device_info));
            }
        }
        if (!read_sensor_info(&device_comps.sensor_info, sizeof(device_comps.sensor_info)))
        {
            if (device_comps.sensor_info.cs != Check_Sum_5A(&device_comps.sensor_info, &device_comps.sensor_info.cs - (unsigned char *)&device_comps.sensor_info))
            {
                memset(&device_comps.sensor_info, 0, sizeof(device_comps.sensor_info));
            }
        }
    }
}


void net_power_off_call_back(void)
{
    hum_comps.send_msg(EM_NORMAL_MODE, 0);
}

static void CalcReportTime(uint8_t *hur,uint8_t *min,uint8_t *sec)
{
    uint32_t  DisPerTimeTotalSecond=(uint32_t)((device_comps.device_addr.addr[6]>>4)*10+(device_comps.device_addr.addr[6]&0x0f))* device_comps.report_param.disFactor;
    uint32_t  Min=DisPerTimeTotalSecond/60;
    uint32_t  DisPerTimehur=Min/60;
    uint32_t  DisPerTimeMin=Min%60;//min
    
    
    *sec=DisPerTimeTotalSecond%60;
    *min=(device_comps.report_param.min+DisPerTimeMin)%60;
    *hur=(device_comps.report_param.hour+DisPerTimehur+(device_comps.report_param.min+DisPerTimeMin)/60)%24;
    
    *sec=(*sec/10<<4)+(*sec%10);
    *min=(*min/10<<4)+(*min%10);
    *hur=(*hur/10<<4)+(*hur%10);
}

static void GSMReturnTimeChk(unsigned char RHur, unsigned char RMin, unsigned char RSec)
{
     unsigned int cmp = device_comps.report_param.u16Minute_Interval;
    if (!cmp)
    {
        device_comps.report_minute_interval_timer = 0;
        return;
    }
    if (cmp < 5)
    {
        cmp = 5;
    }
    // if(device_comps.report_minute_interval_timer>=(unsigned long)cmp*60)
    if (device_comps.report_minute_interval_timer >= cmp)
    {
        if (1)
        {
            if ((device_comps.device_addr.addr[4] != 0) && (device_comps.device_addr.addr[3] != 0))
            {
                if (device_comps.battery_voltage > 30)
                {
                    protocolComps.triggerIrq._bit.intervalTime = 1;
                }
            }
        }
        device_comps.report_minute_interval_timer = 0;
    }
}

static void Timing_interval_report(void)
{
    unsigned char ReportHur;
    unsigned char ReportMin;
    unsigned char ReportSec;
    unsigned char ReportMin_30;
    unsigned char temp[7];

    CalcReportTime(&ReportHur, &ReportMin, &ReportSec);
    if (device_comps.system_time.time.sec == ReportSec)
    {
        device_comps.report_minute_interval_timer++;
        if ((ReportHur == device_comps.system_time.time.hour) && (ReportMin == device_comps.system_time.time.min))
        {
            if ((device_comps.device_addr.addr[4] != 0) && (device_comps.device_addr.addr[3] != 0))
            {
                if (device_comps.battery_voltage > 30)
                {
                    if (device_comps.report_param.hour || device_comps.report_param.min)
                    {
                        protocolComps.triggerIrq._bit.timeAuto = 1;
                        // device_comps.report_minute_interval_timer=0;
                    }
                }
            }
            //	        if(!device_comps.report_param.min_Interval && !device_comps.report_param.hour && !device_comps.report_param.min )
            //	        {
            //               if(rtc_value.day==1 || rtc_value.day==0x11 || rtc_value.day==0x21)
            //               {
            //                  protocolComps.triggerIrq._bit.batteryBlunt=1;
            //               }
            //	        }

            // if (rtc_value.day == 1 || rtc_value.day == 0x11 || rtc_value.day == 0x21)
            // {
            //     device_comps.sw._bit.is_battery_blunting = 1;
            //     device_comps.battery_blunt_time_s = 10;
            // }
        }
       GSMReturnTimeChk(ReportHur, ReportMin, ReportSec);

       // ReportMin_30 = ReportMin + 0x30;
       // if (ReportMin_30 >= 0x60)
       // {
       //     ReportMin_30 -= 0x60;
       // }
        //if (rtc_value.min == ReportMin || rtc_value.min == ReportMin_30)
       // {
           // if (device_comps.calibration_param.is_calibrated)
           // {
                //				unsigned int StoreAddr=device_comps.TimeSegData.store_addr;
                //
                //				if((StoreAddr>= MD_TIME_SEG_DATA_START_ADDR )&&(StoreAddr<=MD_TIME_SEG_DATA_END_ADDR-4))
                //				{
                //                    _24cxx_comps.write(StoreAddr,&device_comps.current_press,4);
                //
                //					StoreAddr+=4;
                //					if(StoreAddr>=MD_TIME_SEG_DATA_END_ADDR)
                //					{
                //					        StoreAddr=MD_TIME_SEG_DATA_START_ADDR;
                //					}
                //					device_comps.TimeSegData.store_addr=StoreAddr;
                //
                //
                //                	temp[0]=0x20;
                //                	temp[1]=rtc_value.year;
                //                	temp[2]=rtc_value.month;
                //                	temp[3]=rtc_value.day;
                //                	temp[4]=rtc_value.hour;
                //                    temp[5]=rtc_value.min;
                //                	temp[6]=rtc_value.sec;
                //
                //					memcpy(device_comps.TimeSegData.lastSampleTime,&temp,sizeof(device_comps.TimeSegData.lastSampleTime));
                //					device_comps.TimeSegData.cs=Check_Sum_5A(&device_comps.TimeSegData, &device_comps.TimeSegData.cs-(unsigned char *)&device_comps.TimeSegData);
                //					device_comps.save_time_seg_data_param(&device_comps.TimeSegData,sizeof(device_comps.TimeSegData));
                //				}
                //				else
                //				{
                //					StoreAddr=MD_TIME_SEG_DATA_START_ADDR;
                //					device_comps.TimeSegData.store_addr=StoreAddr;
                //					device_comps.TimeSegData.cs=Check_Sum_5A(&device_comps.TimeSegData, &device_comps.TimeSegData.cs-(unsigned char *)&device_comps.TimeSegData);
                //					device_comps.save_time_seg_data_param(&device_comps.TimeSegData,sizeof(device_comps.TimeSegData));
                //				}
           // }
      //  }
    }
}

void device_comps_0_5s_task_handle(void)
{
    R_WDT_Restart();
    if (hum_comps.current_mode == EM_SELF_TEST_MODE)
    {
        return;
    }
    device_comps._0_5s_timr_acc++;
    if (device_comps._0_5s_timr_acc > 1)
    {
        if (ircComps.op_window_time > 0)
        {
            ircComps.op_window_time--;
            if (ircComps.op_window_time == 0)
            {
                ircComps.stop();
            }
        }

        if (hum_comps.current_mode == EM_DEBUG_MODE)
        {
            if (mode_comps[hum_comps.current_mode].display_tmr_s > 0)
            {
                mode_comps[hum_comps.current_mode].display_tmr_s--;
                if (!mode_comps[hum_comps.current_mode].display_tmr_s)
                {
                    hum_comps.send_msg(EM_NORMAL_MODE, 0);
                }
            }
        }
        if (hum_comps.current_mode == EM_NORMAL_MODE)
        {
            if (mode_comps[hum_comps.current_mode].display_tmr_s > 0 && mode_comps[hum_comps.current_mode].dis_option != 0)
            {
                mode_comps[hum_comps.current_mode].display_tmr_s--;
                if (!mode_comps[hum_comps.current_mode].display_tmr_s)
                {
                    hum_comps.send_msg(EM_NORMAL_MODE, 0);
                }
            }
        }

        if (netComps.op_window_tmr > 0)
        {
            netComps.op_window_tmr--;
            if (!netComps.op_window_tmr)
            {
                netComps.St._bit.windowTimeOut = 1;
            }
        }

        if (protocolComps.AckTmr > 0)
        {
            protocolComps.AckTmr--;
        }
        device_comps.battery_voltage = get_battery_voltage();

        if (device_comps.battery_blunt_time_s > 0)
        {
            if (netComps.St._bit.running)
            {
                return;
            }
            MD_BAT_BLUNT_CTL_ON;
            device_comps.battery_blunt_time_s--;
            if (!device_comps.battery_blunt_time_s)
            {
                MD_BAT_BLUNT_CTL_OFF;
                device_comps.sw._bit.is_battery_blunting = 0;
            }
        }

        if (!device_comps.sw._bit.rtc_module_err)
        {
            if (!netComps.St._bit.modifyed_time_just)
            {
                R_RTC_Get_CounterValue(&device_comps.system_time.time);
            }
            else
            {
                netComps.St._bit.modifyed_time_just = 0;
            }
        }
        hum_comps.dis_oper_mark._bit.refresh_time = 1;
        hum_comps.dis_oper_mark._bit.refresh_date = 1;
        if(lora_comps.display_rssi_tmr_s>0)
        {
            lora_comps.display_rssi_tmr_s--;
        }
  #if (MD_PRODUCT_NAME == MD_4G)
        if (hum_comps.current_mode == EM_4G_MODE)
        {
            Timing_interval_report();
        }
  #endif
        if (device_comps.system_time.time.hour == 0x21 && device_comps.system_time.time.min == 0x21 && device_comps.system_time.time.sec == 0x21)
        {
            device_comps.gps.sw._bit.isActive = 1;
        }
        // if (device_comps.system_time.time.sec == 0x30)
        // {
        //     device_comps.system_time.cs = Check_Sum_5A(&device_comps.system_time, &device_comps.system_time.cs - (uint8_t *)&device_comps.system_time);
        //     device_comps.save_system_time(&device_comps.system_time, sizeof(device_comps.system_time));
        // }

        device_comps._0_5s_timr_acc = 0;
    } ////1s end////

    if (netComps.AckTmr > 0)
    {
        netComps.AckTmr--;
    }
}

static void device_comps_50ms_task_handle(void)
{
    if (device_comps.buzzer.timer_50ms > 0)
    {
        if (device_comps.buzzer.sw._bit.on)
        {
            R_PCLBUZ0_Start();
            P0 &= 0xFBU;
            PM0 &= 0xFBU;
            device_comps.buzzer.sw._bit.on = 0;
        }
        device_comps.buzzer.timer_50ms--;
        if (!device_comps.buzzer.timer_50ms)
        {
            device_comps.buzzer.stop();
        }
    }
}
static void device_comps_tick_1s_callback(void)
{ 
    static uint32_t cnt = 0;
  #if (MD_EXT_SCI_PERIPH_TYPE == MD_RADAR)
    if (hum_comps.current_mode == EM_DEBUG_MODE)
    {
        if(mode_comps[hum_comps.current_mode].dis_option == 0)
        {   
            if (++cnt > 0)
            {
                sci_comps.send_msg(SCI_FSM_RADAR_GET_MEASURE_DATA, 0, 0);
                cnt = 0;
            }
        }
    }
    else
    {
        if (++cnt >= device_comps.radar_param.sample_interval_s && device_comps.radar_param.sample_interval_s!=0)
        {
            sci_comps.send_msg(SCI_FSM_RADAR_GET_MEASURE_DATA, 0, 0);
            cnt = 0;
        }
    }
  #endif
} 

static void device_comps_task_handle(void) // Execution interval is 200 ms
{
    if (device_comps.sw._bit.is_self_test_completed == 0)
    {
        if (device_comps_self_test())
        {
            device_comps.tick_cnt++;
            if (device_comps.tick_cnt > 40)
            {
          #ifdef MD_IGNORE_ALL_ERR
                device_comps.sw._bit.is_self_test_completed = 1;
          #else
                WDTE = 'R';
          #endif
            }
            hum_comps.dis_oper_mark._bit.refresh_err_code = 1;
        }
        else
        {
            device_comps.sw._bit.is_self_test_completed = 1;
        }
        return;
    }
    if (device_comps.sw._bit.is_initialized == 0)
    {
        read_all_param();
        device_comps.battery_voltage = get_battery_voltage();
        device_comps.tick_cnt = 0;
        device_comps.sw._bit.is_initialized = 1;
    }
    if (hum_comps.dis_oper_mark._bit.test_ok)
    {
        hum_comps.send_msg(EM_NORMAL_MODE, 0);
        hum_comps.dis_oper_mark._bit.test_ok = 0;
    }
    if (!netComps.St._bit.running) //&&(!radComps.sw._bit.running))//&&(!lora_comps.sw._bit.runing))
    {
        if (device_comps.tick_cnt == 5) // every 1s calc press and temperature
        {
            device_comps.current_temp=device_comps.ntc_temp = calc_ntc_temp();
            device_comps.tick_cnt = 0;
        }
        if (device_comps.tick_cnt == 1)
        {
            sample_and_store_ad3_adc_result();
        }
        if (device_comps.tick_cnt == 0)
        {
            device_comps_tick_1s_callback();
        }
        device_comps.tick_cnt++;
    }
}

device_comps_t device_comps =
    {
        "",                                                                // char *desc;
        &device_comps,                                                     // struct _DEVICE_COMPONENTS  *const this;
        {MD_E2PROM_DRIVER_ERR + MD_LORA_MODULE_ERR + MD_RTC_MODULE_ERR}, // device_comps_sw_t sw;
        0,                                                                 // uint32_t tick_cnt;
        0,                                                                 // uint8_t battery_voltage;

        {0}, // int32_t  ad3_convert_result[5];
        0,   // uint16_t ad3_pos;
        0,   // int16_t  ntc_temp;
        0,   // int16_t  current_temp;
        {0}, // temp_comp_param_t temp_comp_param;

        {0},                      // coe_threshold_param_t coe_threshold_param;
        save_coe_threshold_param, // int (*save_coe_threshold_param)(void const *, int);
        {0},                      // gps_param_t  gps_param;
        save_gps_param,           // int (*save_gps_param)(void const *,int);
        {0},                      // manufacturer_info_t manufacturer_info;
        save_manufacturer_info,
        {0},              // device_info_t device_info;
        save_device_info, // int (*save_device_info)(void const *,int);
        {0},              // sensor_info_t sensor_info;
        save_sensor_info, // int (*save_sensor_info)(void const *,int);

        {
            //             struct
            //             {
            //                 union
            //                 {
            //                     unsigned char All;
            //                     struct
            //                     {
            //                         unsigned char on      :1;
            //                         unsigned char running :1;
            //                     }_bit;
            {0},          //                  }sw;
            0,            //                  int timer;
            start_buzzer, //                 void (*start)(int timer);
            stop_buzzer,  //                 void (*stop)(void);
        },                // buzzer_t buzzer;      }

        {0},               // report_param_t report_param;
        save_report_param, // int(*save_report_param)(void const *,int);
        {0},               // access_param_t access_param;
        save_access_param, // int (*save_access_param)(void const *,int);
        {0},               // alarm_param_t alarm_param;
        save_alarm_param,  // int (*save_alarm_param)(void const *,int);

        {0},
        // save_iot_param,

        {0},              // device_addr_t device_addr;
        save_device_addr, // int (*save_device_addr)(void const *,int);
        {0},              // TimeSegData_t TimeSegData;
        {0},              // system_time_t system_time;
        save_system_time, // int (*save_system_time)(void const * , int);

        EM_PARAM_RADAR,   // param_type_t param_type;
        {0},              // radar_param_t  radar_param;
        save_radar_param, // int (*save_radar_param)(void const * , int);

        {0}, // lbs_param_t   lbs_param;
        {0}, // int (*save_lbs_param)(void const * , int);

        0,                     // uint16_t report_minute_interval_timer;
        0,                     // int _0_5s_timr_acc;
        0,                     // int battery_blunt_time_s;
        get_gps_info_from_net, // int (*get_gps_info_from_net)(char const *loc);

        net_power_off_call_back,  // void (*const net_power_off_call_back)(void);
        device_comps_0_5s_task_handle,        // void (*const _0_5s_task_handle)(void);
        device_comps_50ms_task_handle,        // void (*const _50ms_task_handle)(void);
        device_comps_task_handle, // void (*const task_handle)(void);//point to device_comps_task_handle
};