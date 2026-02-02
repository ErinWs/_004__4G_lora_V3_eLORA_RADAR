/********************PORTABLE***********************/
#include "r_cg_macrodriver.h"
#include "base_types.h"
#include "r_cg_userdefine.h"
#include "r_cg_lcd.h"
#include "r_cg_sau.h"
#include "r_cg_rtc.h"
#include "r_cg_adc.h"
#include "r_cg_tau.h"
#include "r_cg_intp.h"
#include "hum.h"
#include "elora.h"
#include "device.h"
#include "24cxx.h"
#include "stdlib.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "modbus.h"
#include "sci_master.h"

#define MD_LORA_INTP_ENABLE() R_INTC0_Start()
#define MD_LORA_INTP_DISABLE() R_INTC0_Stop()
#define nop()  NOP()

#define MD_GET_LORA_AUX_PIN P13_bit.no7

#define MD_LORA_MD0_PIN_RESET P1_bit.no0 = 0
#define MD_LORA_MD0_PIN_SET P1_bit.no0 = 1
#define MD_LORA_MD1_PIN_RESET P2_bit.no7 = 0
#define MD_LORA_MD1_PIN_SET P2_bit.no7 = 1

#define MD_ENTER_CRITICAL_SECTION() DI()
#define MD_EXIT_CRITICAL_SECTION() EI()

static void write_lora_com(uint8_t *const buf, uint16_t len)
{
    // lora_comps.sw._bit.busy=1;
    R_UART2_Send(buf, len);
}

static void enable_lora_com(void)
{
    enable_uart2();
}

static void disable_lora_com(void)
{
    disable_uart2();
}

static uint32_t config_lora_com(uint32_t baud, int16_t parity)
{
    // App_Uart1Cfg(baud, parity);
    if (baud == 9600)
    {
        modify_uart2_baud(3, parity);
    }
    else if (baud == 2400)
    {
        modify_uart2_baud(1, parity);
    }
    return baud;
}

/*************************************PORTABLE END****************************/
#define MD_DATA_ID_READ_MEASURE_INFO 0x901f
#define MD_DATA_ID_READ_ALARM_PARAM 0x9021
#define MD_DATA_ID_READ_DPF_INFO 0x9025
#define MD_DATA_ID_READ_HIGH_INFO 0x9026
#define MD_DATA_ID_READ_4_20MA_INFO 0x9027
#define MD_DATA_ID_READ_AUX_HIGH_H3_INFO 0x9028
#define MD_DATA_ID_READ_RADAR_INFO 0x9029
#define MD_DATA_ID_READ_FLOW_METER_INFO 0x9030


#define MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS 6 //6*50 ms

static uint8_t Check_Sum(uint8_t *Data, uint16_t Len)
{
    uint8_t Sum = 0;
    uint16_t i = 0;
    for (i = 0; i < Len; i++)
    {
        Sum += Data[i];
    }
    return Sum;
}
static uint8_t Check_Sum_5A(const void *Data, uint16_t Len)
{
    uint8_t Sum = 0x5A;
    uint16_t i = 0;
    uint8_t *data = (uint8_t *)Data;
    for (i = 0; i < Len; i++)
    {
        Sum += data[i];
    }
    return Sum;
}

static int32_t formatData4fixDot(int32_t temp, int16_t dot)
{
    if (dot == 6)
    {
        temp /= 100;
    }
    else if (dot == 5)
    {
        temp /= 10;
    }
    else if (dot == 4)
    {
        temp /= 1;
    }
    else if (dot == 3)
    {
        temp *= 10;
    }
    else if (dot == 2)
    {
        temp *= 100;
    }
    else if (dot == 1)
    {
        temp *= 1000;
    }
    else if (dot == 0)
    {
        temp *= 10000;
    }
    return temp;
}

static struct
{
    uint8_t send_buf[64];
    uint8_t recv_buf[64];
    uint8_t recv_pos;
    union
    {
        uint16_t All;
        struct
        {
            volatile uint8_t cmd_waiting : 1;
	} _bit;
    } sw;
    uint8_t update_param_to_module_step;
    uint16_t ack_tmr;
    uint8_t no_ack_times;
    int16_t resp_delay_tmr_50ms;
    int16_t resp_delay_tmr_50ms_init_value;
    uint8_t cmd_type;
    int16_t wakeup_timer_50ms;
    uint16_t app_read_data_id;
    uint8_t app_func_code;
    lora_cfg_info_t cfg_info;

} lora_misc = {0};


static int16_t read_lora_cfg_info(void *buf, int16_t len)
{
    return _24cxx_comps.read(MD_LORA_PARAM_START_ADDR, buf, len);
}

static int16_t save_lora_cfg_info(void *const buf, int16_t len)
{
    lora_cfg_info_t *cfg_info_p = (lora_cfg_info_t *)buf;
    cfg_info_p->cs = Check_Sum_5A(cfg_info_p, &cfg_info_p->cs - (uint8_t *)cfg_info_p);
    return _24cxx_comps.write(MD_LORA_PARAM_START_ADDR, cfg_info_p, sizeof(lora_cfg_info_t));
}


static void lora_awake_mcu_mode(void)
{
    disable_lora_com();
    config_lora_com(9600, 0);
    enable_lora_com();
    lora_misc.recv_pos = 0;
    lora_comps.sw._bit.running = 1;
    MD_LORA_INTP_DISABLE();
}
#define MD_BACK
static void enter_loar_sleep_mode(void)
{
    MD_LORA_MD0_PIN_SET;
    MD_LORA_MD1_PIN_SET;
    disable_lora_com();
    lora_comps.sw._bit.running = 0;
    lora_comps.mode = LORA_EM_SLEEP_MODE;
    MD_LORA_INTP_DISABLE();
}
static void enter_loar_config_mode(void)
{
    MD_LORA_MD0_PIN_SET;
    MD_LORA_MD1_PIN_SET;
    disable_lora_com();
    config_lora_com(9600, 0);
    enable_lora_com();
    lora_comps.sw._bit.running = 1;
    lora_comps.mode = LORA_EM_CFG_MODE;
    MD_LORA_INTP_DISABLE();
}
static void enter_loar_cad_mode(void)
{
    MD_LORA_MD0_PIN_RESET;
    MD_LORA_MD1_PIN_SET;
    disable_lora_com();
    lora_comps.sw._bit.running = 0;
    lora_comps.mode = LORA_EM_CAD_MODE;
    MD_LORA_INTP_ENABLE();
}

static void enter_loar_work_mode(void)
{
    MD_LORA_MD0_PIN_RESET;
    MD_LORA_MD1_PIN_RESET;
    disable_lora_com();
    config_lora_com(9600, 0);
    enable_lora_com();
    lora_comps.sw._bit.running = 1;
    lora_comps.mode = LORA_EM_WORK_MODE;
    MD_LORA_INTP_DISABLE();
}

static int16_t pack_measure_data_to_lora_frame(uint8_t Cmd, uint16_t DataId, uint8_t *buf)//mac end
{
    #define MD_APP_DATA_ID  MD_DATA_ID_READ_RADAR_INFO
    int16_t i = 3;
    int32_t temp = 0;
    buf[0] = lora_misc.cfg_info.netId;
    buf[1] = 0;
    buf[2] = (lora_misc.cfg_info.freq) / 1000 - 410 + lora_misc.cfg_info.netId;

    buf[i++] = lora_misc.cfg_info.nodeId;
    buf[i++] = (Cmd | 0x80);
    buf[i++] = 0;           // Length
    buf[i++] = DataId >> 8; // dataID
    buf[i++] = DataId;
    // add full range ...
    switch (DataId)
    {
    case MD_APP_DATA_ID:
        temp = sci_comps.periph.RADAR.measure_data.current_empty_height_m * 1000;
        buf[i++] = (temp >> 8) & 0xFF;
        buf[i++] = temp & 0xFF;

        temp = 0;
        buf[i++] = (temp >> 8) & 0xFF;
        buf[i++] = temp & 0xFF;

        temp = device_comps.radar_param.mounting_height_fix3dot_m;
        buf[i++] = (temp >> 8) & 0xFF;
        buf[i++] = temp & 0xFF;

        temp = sci_comps.periph.RADAR.measure_data.current_liquid_level_m * 1000;
        buf[i++] = (temp >> 8) & 0xFF;
        buf[i++] = temp & 0xFF;

        buf[i++] = device_comps.radar_param.sample_interval_s/60;
        break;
    default:
        break;
    }

    buf[i++] = device_comps.current_temp >> 8;
    buf[i++] = device_comps.current_temp;

    buf[i++] = device_comps.battery_voltage;

    if ((lora_misc.cfg_info.nodeId & 1) == 0)
    {
        buf[i++] = lora_comps.packageRssi;
    }
    else
    {
        buf[i++] = lora_comps.evnRssi;
    }
    // add other data
    buf[3 + 2] = i + 1 - 4 - 3;
    buf[i] = Check_Sum(buf + 3, i - 3);
    i++;
    return i;
}

static void trigger_sensor_measurement_by_lora_cmd(void)
{
    #if (MD_EXT_SCI_PERIPH_TYPE == MD_RADAR)
    if(hum_comps.current_mode == EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option != 0)
    {

    }
    else
    {
        sci_comps.send_msg(SCI_FSM_RADAR_GET_MEASURE_DATA, 0, 0);
    }
    #endif
}

static uint8_t Pro_lora(uint8_t Cmd, uint8_t *buf, uint8_t len)
{
    uint16_t DataId = ((uint16_t)buf[3] << 8) + buf[4];
    if (Cmd == 0)
    {
        switch (DataId)
        {
            case MD_APP_DATA_ID:
                if (buf[0] == 0xff)
                {
                    lora_misc.resp_delay_tmr_50ms = (uint16_t)lora_misc.cfg_info.nodeId * 8 + (MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS + 9 + 3);
                }
                else
                {
                    lora_misc.resp_delay_tmr_50ms = (MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS + 9 + 3);
                }
                trigger_sensor_measurement_by_lora_cmd();
                enter_loar_sleep_mode();
                lora_misc.wakeup_timer_50ms =0;
                lora_misc.resp_delay_tmr_50ms_init_value = lora_misc.resp_delay_tmr_50ms;
                lora_misc.app_func_code = Cmd;
                lora_misc.app_read_data_id = DataId;
                return len;
            default:
                return 1;
        }
        return len;
    }
    return 1;
}


static uint8_t *lora_comps_check_cfg_com_atom(uint8_t expected_ack_total_len)
{
    uint16_t expected_len = expected_ack_total_len;
    if (lora_misc.recv_pos < expected_len)
    {
        return 0;
    }
    while (lora_misc.recv_pos >= expected_len)
    {
        if (expected_len == 6)
        {
            if (lora_misc.recv_buf[0] == 0xc0)
            {
                return lora_misc.recv_buf;
            }
            else
            {
                lora_misc.recv_pos = lora_misc.recv_pos - 1;
                memmove(lora_misc.recv_buf, lora_misc.recv_buf + 1, lora_misc.recv_pos);
                continue;
            }
        }
        else if (expected_len == 4)
        {
            if (lora_misc.recv_buf[0] == 'O' && lora_misc.recv_buf[1] == 'K' && lora_misc.recv_buf[2] == '\r' && lora_misc.recv_buf[3] == '\n')
            {
                return lora_misc.recv_buf;
            }
            else
            {
                lora_misc.recv_pos = lora_misc.recv_pos - 1;
                memmove(lora_misc.recv_buf, lora_misc.recv_buf + 1, lora_misc.recv_pos);
                continue;
            }
        }
    }
    return 0;
}

static uint8_t *lora_comps_check_cfg_com(uint16_t expected_ack_total_len)
{
    uint8_t *ret;
    MD_ENTER_CRITICAL_SECTION();
    ret=lora_comps_check_cfg_com_atom(expected_ack_total_len);
    MD_EXIT_CRITICAL_SECTION();
    return ret;
}

static uint8_t check_lora_com(uint8_t *Rec_Data, uint8_t Rec_Pos)
{
    uint8_t i = 0;
    if (lora_comps.sw._bit.busy)
    {
        return 0;
    }
    if (Rec_Pos < 1)
    {
        return 0;
    }
    if (lora_comps.mode == LORA_EM_CAD_MODE)
    {
        if (Rec_Pos < 3)
        {
            return 0;
        }
        if (Rec_Data[0] != lora_misc.cfg_info.nodeId && Rec_Data[0] != 0xff)
        {
            return 1;
        }
        if ((Rec_Data[1] != 0x00) && (Rec_Data[1] != 0x01))
        {
            return 1;
        }
        if (Rec_Data[2] > 32)
        {
            return 1;
        }
        if (Rec_Pos < Rec_Data[2] + 4)
        {
            return 0;
        }

        if (Rec_Data[Rec_Data[2] + 4 - 1] != Check_Sum(Rec_Data, Rec_Data[2] + 4 - 1))
        {
            return 1;
        }
        return Pro_lora(Rec_Data[1], Rec_Data, Rec_Data[2] + 4);
    }
    else if (lora_comps.mode == LORA_EM_WORK_MODE)
    {
        switch (lora_misc.cmd_type)
        {
        case 0x73:
            if (1)
            {
                lora_comps.packageRssi = Rec_Data[0];
                // lora_comps.display_rssi_tmr_s = 60;
                return 1;
            }
            break;
        case 0x74:
            if (1)
            {
                // lora_comps.display_rssi_tmr_s = 60;
                if (Rec_Data[0] != 0xff)
                {
                    lora_comps.evnRssi = Rec_Data[0];
                }
                return 1;
            }
            break;
        default:
            return 1;
        }
    }
    return 1;
}

static void  lora_comps_no_ack_handler(void )
{
    lora_misc.ack_tmr=0;
    lora_misc.no_ack_times++;
    lora_misc.sw._bit.cmd_waiting = 0;
    if (lora_misc.no_ack_times >= 2)
    {
        enter_loar_cad_mode();
        lora_misc.no_ack_times = 0;
        lora_misc.update_param_to_module_step=0;
        lora_comps.sw._bit.is_update_lora_param_to_module = 0;
        lora_comps.sw._bit.is_update_param_to_module_success = 0;
    }
}

static uint8_t load_lora_cfg_data_to_buf(uint8_t *buf)
{
    int16_t i = 0;
    union
    {
        uint8_t all;
        struct
        {
            uint8_t air_speed : 3;
            uint8_t uart_baud : 3;
            uint8_t uart_cs : 2;
        } field;

    } speed;
    union
    {
        uint8_t all;
        struct
        {
            uint8_t send_power : 2;
            uint8_t res1 : 1;
            uint8_t wake_time : 3;
            uint8_t io_type : 1;
            uint8_t transmit_type : 1;

        } field;

    } option;
    speed.all = buf[3];
    speed.field.air_speed = 1;

    option.all = buf[5];
    option.field.wake_time = 6;
    option.field.transmit_type = 1;
    buf[i++] = 0xc0;
    buf[i++] = lora_misc.cfg_info.netId;
    buf[i++] = lora_misc.cfg_info.nodeId;
    buf[i++] = speed.all;
    buf[i++] = ((lora_misc.cfg_info.freq) / 1000 - 410 + lora_misc.cfg_info.netId) & 0x1f;
    buf[i++] = option.all;
    return i;
}
static void lora_comps_init(void)
{
    read_lora_cfg_info(&lora_misc.cfg_info, sizeof(lora_misc.cfg_info));
    if (lora_misc.cfg_info.cs != Check_Sum_5A(&lora_misc.cfg_info, &lora_misc.cfg_info.cs - (uint8_t *)&lora_misc.cfg_info))
    {
        lora_misc.cfg_info.trigger_times = 0;
        lora_misc.cfg_info.freq = 410000;
        lora_misc.cfg_info.netId = 0;
        lora_misc.cfg_info.nodeId = 1;

    }
    lora_comps.sw._bit.is_update_lora_param_to_module = 1;
    lora_comps.sw._bit.is_initialized = 1;
}

static void lora_comps_update_param_to_lora_module(void)
{
    switch (lora_misc.update_param_to_module_step)
    {
    case 0:
        if (!lora_misc.sw._bit.cmd_waiting)
        {   
            lora_misc.ack_tmr = 4;
            lora_misc.sw._bit.cmd_waiting = 1;
            enter_loar_config_mode();
        }
        else if (!lora_misc.ack_tmr)
        {
            lora_misc.no_ack_times = 0;
            lora_misc.sw._bit.cmd_waiting = 0;
            lora_misc.update_param_to_module_step++;
        }
        break;
    case 1:
        if (!lora_misc.sw._bit.cmd_waiting)
        {
            uint16_t i = 0;
            lora_misc.send_buf[i++] = 0xc1;
            lora_misc.send_buf[i++] = 0xc1;
            lora_misc.send_buf[i++] = 0xc1;
            memset(lora_misc.recv_buf, 0, sizeof(lora_misc.recv_buf));
            lora_misc.recv_pos = 0;
            write_lora_com(lora_misc.send_buf, i);
            lora_misc.ack_tmr = 20; // 16*50ms=800ms
            lora_misc.sw._bit.cmd_waiting = 1;
        }
        else if (!lora_misc.ack_tmr)
        {
           lora_comps_no_ack_handler();
        }
        else 
        {   
            uint8_t *pdu=lora_comps_check_cfg_com(6);
            if (pdu)
            {
                lora_misc.ack_tmr=0;
                lora_misc.no_ack_times = 0;
                lora_misc.sw._bit.cmd_waiting = 0;
                MD_ENTER_CRITICAL_SECTION();
                memcpy(lora_misc.send_buf, lora_misc.recv_buf, 6);
                MD_EXIT_CRITICAL_SECTION();
                lora_misc.update_param_to_module_step++;
            }
        }
        break;
    case 2:
        if (!lora_misc.sw._bit.cmd_waiting)
        {
            uint16_t i = load_lora_cfg_data_to_buf(lora_misc.send_buf);
            memset(lora_misc.recv_buf, 0, sizeof(lora_misc.recv_buf));
            lora_misc.recv_pos = 0;
            write_lora_com(lora_misc.send_buf, i);
            lora_misc.ack_tmr = 20; // 16*50ms=800ms
            lora_misc.sw._bit.cmd_waiting = 1;
        }
        else if (!lora_misc.ack_tmr)
        {
           lora_comps_no_ack_handler();
        }
        else 
        {   
            uint8_t *pdu=lora_comps_check_cfg_com(4);
            if (pdu)
            {
                lora_misc.ack_tmr=0;
                lora_misc.no_ack_times = 0;
                lora_misc.sw._bit.cmd_waiting = 0;
                lora_misc.update_param_to_module_step++;
            }
        }
        break;
    case 3:
        if (!lora_misc.sw._bit.cmd_waiting)
        {
            enter_loar_work_mode();
            lora_misc.ack_tmr = 3;
            lora_misc.sw._bit.cmd_waiting = 1;
        }
        else if (!lora_misc.ack_tmr)
        {
            lora_misc.ack_tmr=0;
            lora_misc.no_ack_times = 0;
            lora_misc.sw._bit.cmd_waiting = 0;
            lora_misc.update_param_to_module_step=0;
            lora_comps.sw._bit.is_update_lora_param_to_module = 0;
            lora_comps.sw._bit.is_update_param_to_module_success = 1;
            memset(lora_misc.recv_buf, 0, sizeof(lora_misc.recv_buf));
            lora_misc.recv_pos = 0;
            enter_loar_cad_mode();
        }
        break;

    default:
        lora_misc.ack_tmr=0;
        lora_misc.no_ack_times = 0;
        lora_misc.sw._bit.cmd_waiting = 0;
        lora_misc.update_param_to_module_step=0;
        break;
    }
}


#define MD_BACK

static void Deal_lora(void)
{
    uint8_t err = 0;
    do
    {
        err = check_lora_com(lora_misc.recv_buf, lora_misc.recv_pos);
        if (err > 0)
        {
            MD_ENTER_CRITICAL_SECTION();
            memcpy(lora_misc.recv_buf, lora_misc.recv_buf + err, lora_misc.recv_pos - err);
            lora_misc.recv_pos -= err;
            MD_EXIT_CRITICAL_SECTION();
            EI();
        }
    } while (err > 0);
}

static void lora_comps_sendend_callback(void)
{
    lora_comps.sw._bit.busy = 0;
}

static void lora_comps_recv_1byte_callback(uint8_t data)
{
    lora_misc.recv_buf[lora_misc.recv_pos] = data;
    lora_misc.recv_pos += 1;
    lora_misc.recv_pos &= 0x3f;
}

static void lora_comps_aux_irq_callback(void)
{
    if (!MD_GET_LORA_AUX_PIN)
    {
        if (lora_comps.mode == LORA_EM_CAD_MODE)
        {
            lora_awake_mcu_mode();
            lora_misc.wakeup_timer_50ms = 3;
        }
    }
}

static void lora_comps_task_50ms(void)
{
    int16_t i = 0;
    if (lora_misc.ack_tmr > 0)
    {
        lora_misc.ack_tmr--;
    }
    if (lora_misc.wakeup_timer_50ms > 0)
    {
        lora_misc.wakeup_timer_50ms--;
        if (!lora_misc.wakeup_timer_50ms)
        {
            enter_loar_cad_mode();
        }
    }
    if (lora_misc.resp_delay_tmr_50ms > 0)
    {
        lora_misc.resp_delay_tmr_50ms--;
        if (lora_misc.resp_delay_tmr_50ms == lora_misc.resp_delay_tmr_50ms_init_value - MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS)
        {
            enter_loar_work_mode();
        }

        if (lora_misc.resp_delay_tmr_50ms == lora_misc.resp_delay_tmr_50ms_init_value - MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS - 5)
        {
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0x74;
            lora_misc.send_buf[i++] = 0;
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0xf4;
            lora_misc.cmd_type = 0x74;
            write_lora_com(lora_misc.send_buf, i);
            return;
        }
        if (lora_misc.resp_delay_tmr_50ms == lora_misc.resp_delay_tmr_50ms_init_value - MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS - 7)
        {
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0x73;
            lora_misc.send_buf[i++] = 0;
            lora_misc.send_buf[i++] = 0xaf;
            lora_misc.send_buf[i++] = 0xf3;
            lora_misc.cmd_type = 0x73;
            write_lora_com(lora_misc.send_buf, i); // read_rssi
            return;
        }
        if (lora_misc.resp_delay_tmr_50ms == lora_misc.resp_delay_tmr_50ms_init_value - MD_AS32_WORK_MODE_RECV_DELAY_50MS_NUMS - 9)
        {
            enter_loar_sleep_mode();
            lora_misc.cmd_type = 0;
        }
        if (lora_misc.resp_delay_tmr_50ms == 1)
        {
            enter_loar_work_mode();
            lora_misc.wakeup_timer_50ms = 3;
            lora_misc.cmd_type = 0;
        }
        if (lora_misc.resp_delay_tmr_50ms == 0)
        {
            i = pack_measure_data_to_lora_frame(lora_misc.app_func_code, lora_misc.app_read_data_id, lora_misc.send_buf);
            lora_misc.cfg_info.trigger_times++;
            save_lora_cfg_info(&lora_misc.cfg_info, sizeof(lora_misc.cfg_info));
            write_lora_com(lora_misc.send_buf, i);
            
        }
    }
}

static void lora_comps_task_handle(void)
{
    if (!lora_comps.sw._bit.is_initialized)
    {
        lora_comps_init();
        return;
    }
    if (lora_comps.sw._bit.is_update_lora_param_to_module)
    {
        lora_comps_update_param_to_lora_module();
        return;
    }
    if (lora_comps.sw._bit.running)
    {
        Deal_lora();
    }
}

lora_comps_t lora_comps =
{
    "",   // char *desc;
    &lora_misc.cfg_info,    // lora_cfg_info_t  *cfg_info_p;
    save_lora_cfg_info,    // int16_t (*save_cfg_info)(void const *,int16_t);
    LORA_EM_CFG_MODE,    // lora_comps_mode_t mode;
    {0},    // lora_comps_sw_t sw;

    0,    // uint8_t evnRssi;
    0,    // uint8_t packageRssi;
    0,   // uint16_t display_rssi_tmr_s;

    lora_comps_sendend_callback,    // void (*const sendend_callback)(void);
    lora_comps_recv_1byte_callback,    // void (*recv_1byte_callback)(uint8_t data);
    lora_comps_aux_irq_callback,    // void (*aux_interrupt_call_back)(void);
    lora_comps_task_50ms,    // void (*const task_50ms)(void);
    lora_comps_task_handle    // void (*const task_handle)(void);
};
