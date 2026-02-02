#ifndef   HUM_H
#define   HUM_H




#define   MD_HIDE_DISP                  (sizeof(hum_comps.SEG_TAB)-1)
#define   MD_DIS_H                      16
#define   MD_DIS_G                      17
#define   MD_DIS_h                      18
#define   MD_DIS_c                      19
#define   MD_DIS_J                      20
#define   MD_DIS_L                      21
#define   MD_DIS_n                      22
#define   MD_DIS_N                      23
#define   MD_DIS_o                      24
#define   MD_DIS_p                      25
#define   MD_DIS_q                      26
#define   MD_DIS_r                      27
#define   MD_DIS_t                      28
#define   MD_DIS_U                      29
#define   MD_DIS__                      30





typedef enum  
{
	EM_SELF_TEST_MODE=0,    //test mode used
	EM_NORMAL_MODE,
	EM_DEBUG_MODE,
	EM_PWD_MODE,
	EM_PARAM_QUERY_MODE, //param query mode
	EM_PARAM_MODIFY_MODE,//param modify mode
	EM_REPORT_MODE
	//....TODO.....
	
}mode_type_t;

typedef struct _MODE_COMPONENTS//Handling of keys in different modes
{
	char *desc;
	mode_type_t type;
	void (*on_s_key)(void);
	void (*on_m_key)(void);
	void (*on_j_key)(void);
	void (*on_long_s_key)(void);
	void (*on_long_m_key)(void);
	void (*on_long_j_key)(void);
	void (*on_long_s_and_j_key)(void);
	void (*display)(unsigned char opt);
	uint8_t  dis_option;
	uint16_t display_tmr_s;
}mode_comps_t;

typedef enum
{
	EM_NO_KEY,               //em:enum 
	EM_SHORT_KEY,
	EM_LONG_KEY
} key_type_t;

/*	  display erea
      |******0 erea******|	   |********1 erea**********|
                 |**************2 erea****************|
*/

typedef struct _HUM_COMPONENTS
{
	char *desc;
	struct _HUM_COMPONENTS *this;
	int   do_init;//Whether to initialize,1:init 0,no init
	void (*const init)(struct _HUM_COMPONENTS *);
	unsigned long count;            //task_handle Called counter
	
	/******************************lcd seg define******************************/
    const unsigned char  SEG_TAB[33];
    unsigned char dig0_0;
    unsigned char dig0_1;
    unsigned char dot0_pos;
	
	unsigned char dig1_0;
	unsigned char dig1_1;
	unsigned char dig1_2;
	unsigned char dig1_3;
    unsigned char dot1_pos;
	
	unsigned char dig2_0;
	unsigned char dig2_1;
	unsigned char dig2_2;
	unsigned char dig2_3;
	unsigned char dig2_4;
	unsigned char dig2_5;
	unsigned char dot2_pos;

	unsigned char dig3_0;
	unsigned char dig3_1;
	unsigned char dig3_2;
	unsigned char dig3_3;
	unsigned char dig3_4;
	unsigned char dig3_5;
	unsigned char dot3_pos;

    union 
    {
    	unsigned long All;
    	struct{
                unsigned char cur0		            :1;
                unsigned char dis0		            :1;
                unsigned char cur1		            :1;
                unsigned char dis1		            :1;
                unsigned char cur2		            :1;
                unsigned char dis2                  :1;
                unsigned char cur3                  :1;
                unsigned char dis3                   :1;
               
                
                unsigned char refresh_date		    :1;
                unsigned char refresh_time		    :1;
                unsigned char refresh_device_id_high:1;
                unsigned char refresh_device_id_low :1;
                unsigned char refresh_temp		    :1;
                unsigned char refresh_press		    :1;//switch press press unit,data ,time
                unsigned char refresh_option      	:1;
                unsigned char refresh_ver      		:1;
                
                unsigned char res1			 :1;	
                unsigned char refresh_cal_param     :1;
                unsigned char refresh_batt_symbol   :1;
                unsigned char refresh_press_adc	    :1;//debug mode use
                unsigned char refresh_temp_adc	    :1;//debug mode use
                unsigned char test_ok               :1;
                unsigned char refresh_press_max     :1;
                unsigned char refresh_err_code      :1;
                
                unsigned char refresh_res_cal_param :1;
                unsigned char refresh_high_cal_param :1;
                unsigned char refresh_high          :1;
                unsigned char refresh_volume         :1;
                unsigned char refresh_high_adc	    :1;
                unsigned char refresh_param	    :1;
                unsigned char refresh_ntc_temp		    :1;

    	}_bit;
    }dis_oper_mark;
	int cursor_0;//0 line cursor position
	int cursor_1;
	int cursor_2;
	int cursor_3;
	int cursor_0_count;
	int cursor_1_count;
	int cursor_2_count;
	int cursor_3_count;
	/*******************end lcd seg define **************************/ 
	
	mode_type_t   current_mode;
	int16_t up_key;
    int16_t down_key;
	// key_type_t key_type;//[EM_NO_KEY, EM_SHORT_KEY,EM_LONG_KEY]
	// int key;
	uint8_t (* const send_msg)(mode_type_t enter_mode, uint8_t opt);
	key_type_t  (*const get_key)(struct _HUM_COMPONENTS *);
    void (*const task_handle)(void);
	
	
	//TODO
	
}hum_comps_t;
 extern mode_comps_t  mode_comps[];
 extern hum_comps_t   hum_comps;
#endif