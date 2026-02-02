#ifndef  ELORA_H
#define  ELORA_H

#define  MD_ELORA_RSSI_104DBM  ((uint8_t)(-104+164))
#define  MD_ELORA_RSSI_94DBM   ((uint8_t)(-94+164))
#define  MD_ELORA_RSSI_84DBM   ((uint8_t)(-84+164))

typedef struct lora_cfg_info_t
{   
     uint32_t trigger_times;
     uint32_t freq;
     uint8_t  netId;
     uint8_t  nodeId;
     uint8_t  cs;
}lora_cfg_info_t;

typedef union lora_comps_sw_t
{
    uint8_t all;
    struct
    {
        volatile uint8_t busy : 1;
        volatile uint8_t running : 1;
        volatile uint8_t is_initialized : 1;
        volatile uint8_t is_update_lora_param_to_module : 1;
        volatile uint8_t is_update_param_to_module_success : 1;
    } _bit;
}lora_comps_sw_t;

typedef enum lora_comps_mode_t
{  
    LORA_EM_WORK_MODE=0,
    LORA_EM_CFG_MODE,
    LORA_EM_CAD_MODE,
    LORA_EM_SLEEP_MODE
} lora_comps_mode_t;

typedef struct lora_comps_t
{
    char *desc;
    lora_cfg_info_t  *cfg_info_p;
    int16_t (*save_cfg_info)(void * const ,int16_t );
    lora_comps_mode_t mode;
    lora_comps_sw_t sw;

    uint8_t evnRssi;
    uint8_t packageRssi;
    uint16_t display_rssi_tmr_s;

    void (*const sendend_callback)(void);
    void (*recv_1byte_callback)(uint8_t data);
    void (*aux_interrupt_call_back)(void);
    void (*const task_50ms)(void);
    void (*const task_handle)(void);
}lora_comps_t;

extern lora_comps_t lora_comps;

#endif 
