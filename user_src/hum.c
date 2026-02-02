#include "r_cg_macrodriver.h"
#include "r_cg_userdefine.h"
#include "base_types.h"
#include "r_cg_lcd.h"
#include "r_cg_sau.h"
#include "r_cg_rtc.h"
#include "r_cg_adc.h"
#include "system.h"
#include "hum.h"
#include "irc.h"
#include "net.h"
#include "protocol.h"
#include "modbus.h"
#include "device.h"
#include "stdlib.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "elora.h"
#include "sci_master.h"
#include "serial_forwarder.h"

//#define  static 
//key_io

#define   MD_KEY_VDD_ENABLE     NOP()
#define   MD_KEY_VDD_DISABLE    NOP()
#define   MD_K1                 P4_bit.no1   
#define   MD_K2                 P12_bit.no2
#define   MD_K3                 P12_bit.no1
#define   MD_KEY_MASK           (int)0x07
#define   MD_KEY_DATA           ((MD_K1<<2)+(MD_K2<<1)+MD_K3)
#define   MD_S_KEY              0x03//011
#define   MD_M_KEY              0x05//101
#define   MD_J_KEY              0x06//110

#define   MD_09_PIN_LCD_SEG04   SEG4
#define   MD_10_PIN_LCD_SEG05   SEG5
#define   MD_11_PIN_LCD_SEG08   SEG8
#define   MD_12_PIN_LCD_SEG09   SEG9
#define   MD_13_PIN_LCD_SEG10   SEG10
#define   MD_14_PIN_LCD_SEG11   SEG11
#define   MD_15_PIN_LCD_SEG12   SEG12
#define   MD_16_PIN_LCD_SEG13   SEG13
#define   MD_17_PIN_LCD_SEG14   SEG14
#define   MD_18_PIN_LCD_SEG15   SEG15
#define   MD_19_PIN_LCD_SEG16   SEG16
#define   MD_20_PIN_LCD_SEG17   SEG17
#define   MD_21_PIN_LCD_SEG18   SEG18
#define   MD_22_PIN_LCD_SEG19   SEG19
#define   MD_23_PIN_LCD_SEG20   SEG20

#define   MD_DIS_T1_COMMUNICATION       MD_23_PIN_LCD_SEG20|=0x01
#define   MD_DIS_T2_KPA                 MD_23_PIN_LCD_SEG20|=0x02
#define   MD_DIS_T3_PSI                 MD_23_PIN_LCD_SEG20|=0x04
#define   MD_DIS_T4_BAR                 MD_23_PIN_LCD_SEG20|=0x08
#define   MD_DIS_T5_MPA                 MD_09_PIN_LCD_SEG04|=0x08
#define   MD_DIS_T6_CELSIUS             MD_19_PIN_LCD_SEG16|=0x10
#define   MD_DIS_T7_M                   MD_19_PIN_LCD_SEG16|=0x20
#define   MD_DIS_T8_PA                  MD_19_PIN_LCD_SEG16|=0x80
#define   MD_DIS_T9_KGF_CM_2            MD_18_PIN_LCD_SEG15|=0x80
#define   MD_DIS_T10_CELSIUS            MD_15_PIN_LCD_SEG12|=0x80
#define   MD_DIS_T11_MAX                MD_15_PIN_LCD_SEG12|=0x40
#define   MD_DIS_T12_MMH2O              MD_15_PIN_LCD_SEG12|=0x20
#define   MD_DIS_T13_MMHG               MD_15_PIN_LCD_SEG12|=0x10
#define   MD_DIS_T14_INH2O              MD_13_PIN_LCD_SEG10|=0x40
#define   MD_DIS_T15_INHG               MD_13_PIN_LCD_SEG10|=0x20
#define   MD_DIS_T16_V                  MD_13_PIN_LCD_SEG10|=0x10
#define   MD_DIS_T17_MA                 MD_15_PIN_LCD_SEG12|=0x08



#define   MD_DIS_P1_DIG0_1_DOT                MD_21_PIN_LCD_SEG18|=0x08
#define   MD_DIS_P2_DIG1_3_DOT                MD_11_PIN_LCD_SEG08|=0x08
#define   MD_DIS_P3_DIG1_2_DOT                MD_19_PIN_LCD_SEG16|=0x08
#define   MD_DIS_P4_DIG1_1_DOT                MD_17_PIN_LCD_SEG14|=0x08
#define   MD_DIS_P5_DIG2_5_DOT                MD_22_PIN_LCD_SEG19|=0x80
#define   MD_DIS_P6_DIG2_4_DOT                MD_20_PIN_LCD_SEG17|=0x80
#define   MD_DIS_P7_DIG2_3_DOT                MD_10_PIN_LCD_SEG05|=0x80
#define   MD_DIS_P8_DIG2_2_DOT                MD_12_PIN_LCD_SEG09|=0x80
#define   MD_DIS_P9_DIG2_1_DOT                MD_16_PIN_LCD_SEG13|=0x80
#define   MD_DIS_P10_DIG0_0_DOT               MD_19_PIN_LCD_SEG16|=0x40

#define   MD_DIS_COL                    MD_13_PIN_LCD_SEG10|=0x80

#define   MD_DIS_D1_BAT                 MD_13_PIN_LCD_SEG10|=0x08
#define   MD_DIS_D2_BAT                 MD_13_PIN_LCD_SEG10|=0x01
#define   MD_DIS_D3_BAT                 MD_13_PIN_LCD_SEG10|=0x04
#define   MD_DIS_D4_BAT                 MD_13_PIN_LCD_SEG10|=0x02

#define   MD_DIS_N1_CSQ                 MD_14_PIN_LCD_SEG11|=0x01
#define   MD_DIS_N2_CSQ                 MD_14_PIN_LCD_SEG11|=0x02
#define   MD_DIS_N3_CSQ                 MD_14_PIN_LCD_SEG11|=0x04
#define   MD_DIS_N4_CSQ                 MD_14_PIN_LCD_SEG11|=0x08

#define   MD_HIDE_T1_COMMUNICATION       MD_23_PIN_LCD_SEG20&=~0x01
#define   MD_HIDE_T2_KPA                 MD_23_PIN_LCD_SEG20&=~0x02
#define   MD_HIDE_T3_PSI                 MD_23_PIN_LCD_SEG20&=~0x04
#define   MD_HIDE_T4_BAR                 MD_23_PIN_LCD_SEG20&=~0x08
#define   MD_HIDE_T5_MPA                 MD_09_PIN_LCD_SEG04&=~0x08
#define   MD_HIDE_T6_CELSIUS             MD_19_PIN_LCD_SEG16&=~0x10
#define   MD_HIDE_T7_M                   MD_19_PIN_LCD_SEG16&=~0x20
#define   MD_HIDE_T8_PA                  MD_19_PIN_LCD_SEG16&=~0x80
#define   MD_HIDE_T9_KGF_CM_2            MD_18_PIN_LCD_SEG15&=~0x80
#define   MD_HIDE_T10_CELSIUS            MD_15_PIN_LCD_SEG12&=~0x80
#define   MD_HIDE_T11_MAX                MD_15_PIN_LCD_SEG12&=~0x40
#define   MD_HIDE_T12_MMH2O              MD_15_PIN_LCD_SEG12&=~0x20
#define   MD_HIDE_T13_MMHG               MD_15_PIN_LCD_SEG12&=~0x10
#define   MD_HIDE_T14_INH2O              MD_13_PIN_LCD_SEG10&=~0x40
#define   MD_HIDE_T15_INHG               MD_13_PIN_LCD_SEG10&=~0x20
#define   MD_HIDE_T16_V                  MD_13_PIN_LCD_SEG10&=~0x10
#define   MD_HIDE_T17_MA                 MD_15_PIN_LCD_SEG12&=~0x08

#define   MD_HIDE_P1_DIG0_1_DOT                 MD_21_PIN_LCD_SEG18&=~0x08
#define   MD_HIDE_P2_DIG1_3_DOT                 MD_11_PIN_LCD_SEG08&=~0x08
#define   MD_HIDE_P3_DIG1_2_DOT                 MD_19_PIN_LCD_SEG16&=~0x08
#define   MD_HIDE_P4_DIG1_1_DOT                 MD_17_PIN_LCD_SEG14&=~0x08
#define   MD_HIDE_P5_DIG2_5_DOT                 MD_22_PIN_LCD_SEG19&=~0x80
#define   MD_HIDE_P6_DIG2_4_DOT                 MD_20_PIN_LCD_SEG17&=~0x80
#define   MD_HIDE_P7_DIG2_3_DOT                 MD_10_PIN_LCD_SEG05&=~0x80
#define   MD_HIDE_P8_DIG2_2_DOT                 MD_12_PIN_LCD_SEG09&=~0x80
#define   MD_HIDE_P9_DIG2_1_DOT                 MD_16_PIN_LCD_SEG13&=~0x80
#define   MD_HIDE_P10_DIG0_0_DOT                MD_19_PIN_LCD_SEG16&=~0x40
#define   MD_HIDE_COL                    MD_13_PIN_LCD_SEG10&=~0x80

#define   MD_HIDE_D1_BAT                 MD_13_PIN_LCD_SEG10&=~0x08
#define   MD_HIDE_D2_BAT                 MD_13_PIN_LCD_SEG10&=~0x01
#define   MD_HIDE_D3_BAT                 MD_13_PIN_LCD_SEG10&=~0x04
#define   MD_HIDE_D4_BAT                 MD_13_PIN_LCD_SEG10&=~0x02

#define   MD_HIDE_N1_CSQ                 MD_14_PIN_LCD_SEG11&=~0x01
#define   MD_HIDE_N2_CSQ                 MD_14_PIN_LCD_SEG11&=~0x02
#define   MD_HIDE_N3_CSQ                 MD_14_PIN_LCD_SEG11&=~0x04
#define   MD_HIDE_N4_CSQ                 MD_14_PIN_LCD_SEG11&=~0x08

static void nop(void)
{
    NOP();
}


static void delay_us(int t)
{
    while(t>0)
    {
        NOP();NOP();
        t--;
    }
}

long format4fixDataToCalDot(long temp,int dot)
{
    if(dot==6)
    {
        temp*=100;
    }
    else if(dot==5)
    {
        temp*=10;
    }
    else if(dot==4)
    {
        temp/=1;
    }
    else if(dot==3)
    {
        temp/=10;
    }
    else if(dot==2)
    {
        temp/=100;
    }
    else if(dot==1)
    {
        temp/=1000;
    }
    else if(dot==0)
    {
        temp/=10000;
    }
    return temp;
}

static void dis_all_unit(void)
{
    MD_DIS_T1_COMMUNICATION;
    MD_DIS_T2_KPA;
    MD_DIS_T3_PSI;
    MD_DIS_T4_BAR;
    MD_DIS_T5_MPA;
    MD_DIS_T6_CELSIUS;
    MD_DIS_T7_M;
    MD_DIS_T8_PA;
    MD_DIS_T9_KGF_CM_2;
    MD_DIS_T10_CELSIUS;
    MD_DIS_T11_MAX;
    MD_DIS_T12_MMH2O;
    MD_DIS_T13_MMHG;
    MD_DIS_T14_INH2O;
    MD_DIS_T15_INHG;
    MD_DIS_T16_V;
    MD_DIS_T17_MA;



    MD_DIS_P1_DIG0_1_DOT;
    MD_DIS_P2_DIG1_3_DOT;
    MD_DIS_P3_DIG1_2_DOT;
    MD_DIS_P4_DIG1_1_DOT;
    MD_DIS_P5_DIG2_5_DOT;
    MD_DIS_P6_DIG2_4_DOT;
    MD_DIS_P7_DIG2_3_DOT;
    MD_DIS_P8_DIG2_2_DOT;
    MD_DIS_P9_DIG2_1_DOT;
    MD_DIS_P10_DIG0_0_DOT;

    MD_DIS_COL;

    MD_DIS_D1_BAT;
    MD_DIS_D2_BAT;
    MD_DIS_D3_BAT;
    MD_DIS_D4_BAT;

    MD_DIS_N1_CSQ;
    MD_DIS_N2_CSQ;
    MD_DIS_N3_CSQ;
    MD_DIS_N4_CSQ;
    
}
static void hide_line2_all_unit(void)
{
   // MD_HIDE_T1_COMMUNICATION;
    MD_HIDE_T2_KPA;
    MD_HIDE_T3_PSI;
    MD_HIDE_T4_BAR;
    MD_HIDE_T5_MPA;
    MD_HIDE_T6_CELSIUS;
    MD_HIDE_T7_M;
    MD_HIDE_T8_PA;
    MD_HIDE_T9_KGF_CM_2;
    //MD_HIDE_T10_CELSIUS;
    MD_HIDE_T11_MAX;
    MD_HIDE_T12_MMH2O;
    MD_HIDE_T13_MMHG;
    MD_HIDE_T14_INH2O;
    MD_HIDE_T15_INHG;
    MD_HIDE_T16_V;
    MD_HIDE_T17_MA;

//    MD_HIDE_P1_DIG0_1_DOT;
//    MD_HIDE_P2_DOT;
//    MD_HIDE_P3_DOT;
//    MD_HIDE_P4_DOT;
//    MD_HIDE_P5_DOT;
//    MD_HIDE_P6_DOT;
//    MD_HIDE_P7_DOT;
//    MD_HIDE_P8_DOT;
//    MD_HIDE_P9_DOT;
//    MD_HIDE_P10_DOT;
//
     MD_HIDE_COL;

    //MD_HIDE_D1_BAT;
    //MD_HIDE_D2_BAT;
    //MD_HIDE_D3_BAT;
    //MD_HIDE_D4_BAT;
    //MD_HIDE_N1_CSQ;
    //MD_HIDE_N2_CSQ;
    //MD_HIDE_N3_CSQ;
    //MD_HIDE_N4_CSQ;


}

void clr_lcd(void)
{
    MD_09_PIN_LCD_SEG04=0;
    MD_10_PIN_LCD_SEG05=0;   
    MD_11_PIN_LCD_SEG08=0;  
    MD_12_PIN_LCD_SEG09=0;   
    MD_13_PIN_LCD_SEG10=0;   
    MD_14_PIN_LCD_SEG11=0;   
    MD_15_PIN_LCD_SEG12=0;   
    MD_16_PIN_LCD_SEG13=0;   
    MD_17_PIN_LCD_SEG14=0;   
    MD_18_PIN_LCD_SEG15=0;   
    MD_19_PIN_LCD_SEG16=0;   
    MD_20_PIN_LCD_SEG17=0;   
    MD_21_PIN_LCD_SEG18=0;   
    MD_22_PIN_LCD_SEG19=0;   
    MD_23_PIN_LCD_SEG20=0;
}
static void MD_DISPLAY_WRITE_D0_0(uint8_t a)	//  D00  H   L 
{
    MD_09_PIN_LCD_SEG04&=0xf8;
    MD_HIDE_P10_DIG0_0_DOT;
    MD_09_PIN_LCD_SEG04|=hum_comps.SEG_TAB[a]>>4;
   
    MD_20_PIN_LCD_SEG17&=0xf0;
    MD_20_PIN_LCD_SEG17|=hum_comps.SEG_TAB[a]&0x0f;
 
}
static void MD_DISPLAY_WRITE_D0_1(uint8_t a)//  D01  H   L 
{

    MD_21_PIN_LCD_SEG18&=0xf0;
    MD_21_PIN_LCD_SEG18|=hum_comps.SEG_TAB[a]>>4;
    if(hum_comps.dot0_pos==1)  MD_21_PIN_LCD_SEG18|=0x08;
    MD_22_PIN_LCD_SEG19&=0xf0;
    MD_22_PIN_LCD_SEG19|=hum_comps.SEG_TAB[a]&0x0f;
}



static void MD_DISPLAY_WRITE_D1_0(uint8_t a)	//  D02  H   L 
{
    MD_15_PIN_LCD_SEG12&=0xf8;
    MD_15_PIN_LCD_SEG12|=hum_comps.SEG_TAB[a]>>4;
    MD_16_PIN_LCD_SEG13&=0xf0;
    MD_16_PIN_LCD_SEG13|=hum_comps.SEG_TAB[a]&0x0f;
    
    
}
static void MD_DISPLAY_WRITE_D1_1(uint8_t a)	//  D03  H   L 
{
    MD_17_PIN_LCD_SEG14&=0xf0;
    MD_17_PIN_LCD_SEG14|=hum_comps.SEG_TAB[a]>>4;
    if(hum_comps.dot1_pos==1)  MD_17_PIN_LCD_SEG14|=0x08;
    MD_18_PIN_LCD_SEG15&=0xf0;
    MD_18_PIN_LCD_SEG15|=hum_comps.SEG_TAB[a]&0x0f;
}

static void MD_DISPLAY_WRITE_D1_2(uint8_t a)//  D04  H   L  
{

    MD_19_PIN_LCD_SEG16&=0xf0;
    MD_19_PIN_LCD_SEG16|=hum_comps.SEG_TAB[a]>>4;
    if(hum_comps.dot1_pos==2)  MD_19_PIN_LCD_SEG16|=0x08;
    MD_12_PIN_LCD_SEG09&=0xf0;
    MD_12_PIN_LCD_SEG09|=hum_comps.SEG_TAB[a]&0x0f;
    
}

                 //  D10  H   L  
 static void  MD_DISPLAY_WRITE_D1_3(uint8_t a)   
 {
    MD_11_PIN_LCD_SEG08&=0xf0;
    MD_11_PIN_LCD_SEG08|=hum_comps.SEG_TAB[a]>>4;
    if(hum_comps.dot1_pos==3)  MD_11_PIN_LCD_SEG08|=0x08;
    MD_10_PIN_LCD_SEG05&=0xf0;
    MD_10_PIN_LCD_SEG05|=hum_comps.SEG_TAB[a]&0x0f;
 }

 
 static void  MD_DISPLAY_WRITE_D2_0(uint8_t a) //  D11  H   L
 {
    MD_18_PIN_LCD_SEG15&=0x8f;
    MD_18_PIN_LCD_SEG15|=hum_comps.SEG_TAB[a]&0xf0;
    MD_17_PIN_LCD_SEG14&=0x0f;
    MD_17_PIN_LCD_SEG14|=hum_comps.SEG_TAB[a]<<4;
 }
 
 static void  MD_DISPLAY_WRITE_D2_1(uint8_t a) //  D12  H   L 
 {
    MD_16_PIN_LCD_SEG13&=0x0f;
    MD_16_PIN_LCD_SEG13|=hum_comps.SEG_TAB[a]&0xf0;
    if(hum_comps.dot2_pos==1)((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?(MD_DIS_P9_DIG2_1_DOT) :(MD_HIDE_P9_DIG2_1_DOT)):(MD_DIS_P9_DIG2_1_DOT);
    MD_14_PIN_LCD_SEG11&=0x0f;
    MD_14_PIN_LCD_SEG11|=hum_comps.SEG_TAB[a]<<4;
 }
 static void  MD_DISPLAY_WRITE_D2_2(uint8_t a) //  D11  H   L
 {
    MD_12_PIN_LCD_SEG09&=0x0f;
    MD_12_PIN_LCD_SEG09|=hum_comps.SEG_TAB[a]&0xf0;
   if(hum_comps.dot2_pos==2)((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?(MD_DIS_P8_DIG2_2_DOT) :(MD_HIDE_P8_DIG2_2_DOT)):(MD_DIS_P8_DIG2_2_DOT);
    MD_11_PIN_LCD_SEG08&=0x0f;
    MD_11_PIN_LCD_SEG08|=hum_comps.SEG_TAB[a]<<4;
 }
 static void  MD_DISPLAY_WRITE_D2_3(uint8_t a) //  D12  H   L 
 {
    MD_10_PIN_LCD_SEG05&=0x0f;
    MD_10_PIN_LCD_SEG05|=hum_comps.SEG_TAB[a]&0xf0;
    if(hum_comps.dot2_pos==3) ((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?(MD_DIS_P7_DIG2_3_DOT) :(MD_HIDE_P7_DIG2_3_DOT)):(MD_DIS_P7_DIG2_3_DOT);
    MD_09_PIN_LCD_SEG04&=0x0f;
    MD_09_PIN_LCD_SEG04|=hum_comps.SEG_TAB[a]<<4;
 }
 static void  MD_DISPLAY_WRITE_D2_4(uint8_t a) //  D12  H   L 
 {
    MD_20_PIN_LCD_SEG17&=0x0f;
    MD_20_PIN_LCD_SEG17|=hum_comps.SEG_TAB[a]&0xf0;
    if(hum_comps.dot2_pos==4) ((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?(MD_DIS_P6_DIG2_4_DOT) :(MD_HIDE_P6_DIG2_4_DOT)):(MD_DIS_P6_DIG2_4_DOT);
    MD_21_PIN_LCD_SEG18&=0x0f;
    MD_21_PIN_LCD_SEG18|=hum_comps.SEG_TAB[a]<<4;
 }
 static void  MD_DISPLAY_WRITE_D2_5(uint8_t a) //  D12  H   L 
  {
    MD_22_PIN_LCD_SEG19&=0x0f;
    MD_22_PIN_LCD_SEG19|=hum_comps.SEG_TAB[a]&0xf0;
    if(hum_comps.dot2_pos==5) ((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?(MD_DIS_P5_DIG2_5_DOT) :(MD_HIDE_P5_DIG2_5_DOT)):(MD_DIS_P5_DIG2_5_DOT);
    MD_23_PIN_LCD_SEG20&=0x0f;
    MD_23_PIN_LCD_SEG20|=hum_comps.SEG_TAB[a]<<4;
  }


static void MD_DISPLAY_WRITE_D3_0(uint8_t a)  //  D02  H   L 
 {
     MD_15_PIN_LCD_SEG12&=0xf8;
     MD_15_PIN_LCD_SEG12|=hum_comps.SEG_TAB[a]>>4;
     MD_16_PIN_LCD_SEG13&=0xf0;
     MD_16_PIN_LCD_SEG13|=hum_comps.SEG_TAB[a]&0x0f;
     
     
 }
 static void MD_DISPLAY_WRITE_D3_1(uint8_t a)  //  D03  H   L 
 {
     MD_17_PIN_LCD_SEG14&=0xf0;
     MD_17_PIN_LCD_SEG14|=hum_comps.SEG_TAB[a]>>4;
     if(hum_comps.dot3_pos==1)  MD_17_PIN_LCD_SEG14|=0x08;
     MD_18_PIN_LCD_SEG15&=0xf0;
     MD_18_PIN_LCD_SEG15|=hum_comps.SEG_TAB[a]&0x0f;
 }
 
 static void MD_DISPLAY_WRITE_D3_2(uint8_t a)//  D04  H   L  
 {
 
     MD_19_PIN_LCD_SEG16&=0xf0;
     MD_19_PIN_LCD_SEG16|=hum_comps.SEG_TAB[a]>>4;
     if(hum_comps.dot3_pos==2)  MD_19_PIN_LCD_SEG16|=0x08;
     MD_12_PIN_LCD_SEG09&=0xf0;
     MD_12_PIN_LCD_SEG09|=hum_comps.SEG_TAB[a]&0x0f;
     
 }
 
                  //  D10  H   L  
  static void  MD_DISPLAY_WRITE_D3_3(uint8_t a)   
  {
     MD_11_PIN_LCD_SEG08&=0xf0;
     MD_11_PIN_LCD_SEG08|=hum_comps.SEG_TAB[a]>>4;
     if(hum_comps.dot3_pos==3)  MD_11_PIN_LCD_SEG08|=0x08;
     MD_10_PIN_LCD_SEG05&=0xf0;
     MD_10_PIN_LCD_SEG05|=hum_comps.SEG_TAB[a]&0x0f;
  }

  static void MD_DISPLAY_WRITE_D3_4(uint8_t a)  //  D00  H   L 
  {
      MD_09_PIN_LCD_SEG04&=0xf8;
      MD_HIDE_P10_DIG0_0_DOT;
      MD_09_PIN_LCD_SEG04|=hum_comps.SEG_TAB[a]>>4;
     if(hum_comps.dot3_pos==4)  MD_DIS_P10_DIG0_0_DOT;
      MD_20_PIN_LCD_SEG17&=0xf0;
      MD_20_PIN_LCD_SEG17|=hum_comps.SEG_TAB[a]&0x0f;
   
  }
  static void MD_DISPLAY_WRITE_D3_5(uint8_t a)//  D01  H   L 
  {
  
      MD_21_PIN_LCD_SEG18&=0xf0;
      MD_21_PIN_LCD_SEG18|=hum_comps.SEG_TAB[a]>>4;
      if(hum_comps.dot3_pos==5)  MD_21_PIN_LCD_SEG18|=0x08;
      MD_22_PIN_LCD_SEG19&=0xf0;
      MD_22_PIN_LCD_SEG19|=hum_comps.SEG_TAB[a]&0x0f;
  }
  



static void display_line3_data(void)//display 3th line data
{
   #define MD_DIS_ALL_3_LINE_DATA (MD_DISPLAY_WRITE_D3_5(hum_comps.dig3_5),MD_DISPLAY_WRITE_D3_4(hum_comps.dig3_4),MD_DISPLAY_WRITE_D3_3(hum_comps.dig3_3),MD_DISPLAY_WRITE_D3_2(hum_comps.dig3_2),MD_DISPLAY_WRITE_D3_1(hum_comps.dig3_1),MD_DISPLAY_WRITE_D3_0(hum_comps.dig3_0))
   #define MD_HID_ALL_3_LINE_DATA (MD_DISPLAY_WRITE_D3_5(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D3_4(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D3_3(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D3_2(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D3_1(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D3_0(MD_HIDE_DISP)    )
   if(hum_comps.cursor_3>-1)
   {
        MD_DISPLAY_WRITE_D3_5(hum_comps.dig3_5);
        MD_DISPLAY_WRITE_D3_4(hum_comps.dig3_4);
        MD_DISPLAY_WRITE_D3_3(hum_comps.dig3_3);
        MD_DISPLAY_WRITE_D3_2(hum_comps.dig3_2);
        MD_DISPLAY_WRITE_D3_1(hum_comps.dig3_1);
        MD_DISPLAY_WRITE_D3_0(hum_comps.dig3_0);
   }
   else
   {
   
 ((hum_comps.cursor_3==-1)&&(hum_comps.dis_oper_mark._bit.cur3))?((hum_comps.dis_oper_mark._bit.dis3)?MD_DIS_ALL_3_LINE_DATA                  :MD_HID_ALL_3_LINE_DATA             ):MD_DIS_ALL_3_LINE_DATA;
   }
   #undef MD_DIS_ALL_3_LINE_DATA
   #undef MD_HID_ALL_3_LINE_DATA

}
static void display_line2_data(void)//display 0th line data
{
   
       #define MD_DIS_ALL_2_LINE_DATA (MD_DISPLAY_WRITE_D2_5(hum_comps.dig2_5),MD_DISPLAY_WRITE_D2_4(hum_comps.dig2_4),MD_DISPLAY_WRITE_D2_3(hum_comps.dig2_3),MD_DISPLAY_WRITE_D2_2(hum_comps.dig2_2),MD_DISPLAY_WRITE_D2_1(hum_comps.dig2_1),MD_DISPLAY_WRITE_D2_0(hum_comps.dig2_0))
       #define MD_HID_ALL_2_LINE_DATA (MD_DISPLAY_WRITE_D2_5(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D2_4(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D2_3(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D2_2(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D2_1(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D2_0(MD_HIDE_DISP)    )
       if(hum_comps.cursor_2>-1)
       {
            ((hum_comps.cursor_2==5)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_5(hum_comps.dig2_5):MD_DISPLAY_WRITE_D2_5(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_5(hum_comps.dig2_5);
            ((hum_comps.cursor_2==4)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_4(hum_comps.dig2_4):MD_DISPLAY_WRITE_D2_4(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_4(hum_comps.dig2_4);
            ((hum_comps.cursor_2==3)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_3(hum_comps.dig2_3):MD_DISPLAY_WRITE_D2_3(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_3(hum_comps.dig2_3);
            ((hum_comps.cursor_2==2)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_2(hum_comps.dig2_2):MD_DISPLAY_WRITE_D2_2(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_2(hum_comps.dig2_2);
            ((hum_comps.cursor_2==1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_1(hum_comps.dig2_1):MD_DISPLAY_WRITE_D2_1(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_1(hum_comps.dig2_1);
            ((hum_comps.cursor_2==0)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DISPLAY_WRITE_D2_0(hum_comps.dig2_0):MD_DISPLAY_WRITE_D2_0(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D2_0(hum_comps.dig2_0);
        }
        else
        {
            ((hum_comps.cursor_2==-1)&&(hum_comps.dis_oper_mark._bit.cur2))?((hum_comps.dis_oper_mark._bit.dis2)?MD_DIS_ALL_2_LINE_DATA                  :MD_HID_ALL_2_LINE_DATA             ):MD_DIS_ALL_2_LINE_DATA;
        }
       #undef MD_DIS_ALL_2_LINE_DATA
       #undef MD_HID_ALL_2_LINE_DATA
}

static void display_line1_data(void)//display 1th line data
{
     #define MD_DIS_ALL_1_LINE_DATA (MD_DISPLAY_WRITE_D1_3(hum_comps.dig1_3),MD_DISPLAY_WRITE_D1_2(hum_comps.dig1_2),MD_DISPLAY_WRITE_D1_1(hum_comps.dig1_1),MD_DISPLAY_WRITE_D1_0(hum_comps.dig1_0))
     #define MD_HID_ALL_1_LINE_DATA (MD_DISPLAY_WRITE_D1_3(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D1_2(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D1_1(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D1_0(MD_HIDE_DISP)    )
     if(hum_comps.cursor_1>-1)
     {
        ((hum_comps.cursor_1==3)&&(hum_comps.dis_oper_mark._bit.cur1))?((hum_comps.dis_oper_mark._bit.dis1)?MD_DISPLAY_WRITE_D1_3(hum_comps.dig1_3):MD_DISPLAY_WRITE_D1_3(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D1_3(hum_comps.dig1_3);
        ((hum_comps.cursor_1==2)&&(hum_comps.dis_oper_mark._bit.cur1))?((hum_comps.dis_oper_mark._bit.dis1)?MD_DISPLAY_WRITE_D1_2(hum_comps.dig1_2):MD_DISPLAY_WRITE_D1_2(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D1_2(hum_comps.dig1_2);
        ((hum_comps.cursor_1==1)&&(hum_comps.dis_oper_mark._bit.cur1))?((hum_comps.dis_oper_mark._bit.dis1)?MD_DISPLAY_WRITE_D1_1(hum_comps.dig1_1):MD_DISPLAY_WRITE_D1_1(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D1_1(hum_comps.dig1_1);
        ((hum_comps.cursor_1==0)&&(hum_comps.dis_oper_mark._bit.cur1))?((hum_comps.dis_oper_mark._bit.dis1)?MD_DISPLAY_WRITE_D1_0(hum_comps.dig1_0):MD_DISPLAY_WRITE_D1_0(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D1_0(hum_comps.dig1_0);
     }
     else
     {
       ((hum_comps.cursor_1==-1)&&(hum_comps.dis_oper_mark._bit.cur1))?((hum_comps.dis_oper_mark._bit.dis1)?MD_DIS_ALL_1_LINE_DATA                  :MD_HID_ALL_1_LINE_DATA             ):MD_DIS_ALL_1_LINE_DATA;
     }
      #undef MD_DIS_ALL_1_LINE_DATA
      #undef MD_HID_ALL_1_LINE_DATA
}

static void display_line0_data(void)//display 1th line data
{
     #define MD_DIS_ALL_0_LINE_DATA (MD_DISPLAY_WRITE_D0_1(hum_comps.dig0_1),MD_DISPLAY_WRITE_D0_0(hum_comps.dig0_0))
     #define MD_HID_ALL_0_LINE_DATA (MD_DISPLAY_WRITE_D0_1(MD_HIDE_DISP)    ,MD_DISPLAY_WRITE_D0_0(MD_HIDE_DISP)    )
     if(hum_comps.cursor_0>-1)
     {
        ((hum_comps.cursor_0==1)&&(hum_comps.dis_oper_mark._bit.cur0))?((hum_comps.dis_oper_mark._bit.dis0)?MD_DISPLAY_WRITE_D0_1(hum_comps.dig0_1):MD_DISPLAY_WRITE_D0_1(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D0_1(hum_comps.dig0_1);
        ((hum_comps.cursor_0==0)&&(hum_comps.dis_oper_mark._bit.cur0))?((hum_comps.dis_oper_mark._bit.dis0)?MD_DISPLAY_WRITE_D0_0(hum_comps.dig0_0):MD_DISPLAY_WRITE_D0_0(MD_HIDE_DISP)):MD_DISPLAY_WRITE_D0_0(hum_comps.dig0_0);
     }
     else
     {
       ((hum_comps.cursor_0==-1)&&(hum_comps.dis_oper_mark._bit.cur0))?((hum_comps.dis_oper_mark._bit.dis0)?MD_DIS_ALL_0_LINE_DATA                  :MD_HID_ALL_0_LINE_DATA             ):MD_DIS_ALL_0_LINE_DATA;
     }
      #undef MD_DIS_ALL_1_LINE_DATA
      #undef MD_HID_ALL_1_LINE_DATA
}



static int32_t isNum(int dig)
{
    if(dig<10)
    {
        return dig;
    }
    else 
    {
        return 0;
    }
}

static int32_t get_line2_num(void)
{
    int32_t num=isNum(hum_comps.dig2_5)*100000+isNum(hum_comps.dig2_4)*10000
            +isNum(hum_comps.dig2_3)*1000+isNum(hum_comps.dig2_2)*100
            +isNum(hum_comps.dig2_1)*10+isNum(hum_comps.dig2_0);
    return num; 
}

static void hide_zero(uint8_t  *const hi_addr,uint8_t total_width,uint8_t reserved_num)//Number of digits reserved
{
	int16_t i=0;
	uint8_t  *buf=hi_addr;
	for(i=0;i<total_width-reserved_num;i++)
	{
//		if(*(buf-i)>0 && *(buf-i)<10)
//		{
//			break;
//		}
//		else
//		{
//			*(buf-i)=MD_HIDE_DISP;
//				
//		}
        if(*(buf-i)==0)
		{
			
			*(buf-i)=MD_HIDE_DISP;
		}
		else
		{
			break;
				
		}
	}
}

static uint8_t Check_Sum_5A( const void* Data,uint8_t Len)
{
    uint8_t Sum=0x5A;
    uint8_t i=0;
	uint8_t *data=(uint8_t *)Data;
    for(i=0;i<Len;i++)
    {
        Sum+=data[i];
    }
    return Sum;
}

static uint8_t lg(const int32_t n)
{   
    if(n==1)
    {
        return 0;
    }
    if(n==10)
    {
        return 1;
    }
    if(n==100)
    {
        return 2;
    }
    if(n==1000)
    {
        return 3;
    }
    if(n==10000)
    {
        return 4;
    }
    if(n==100000)
    {
        return 5;
    }
    if(n==1000000)
    {
        return 6;
    }
    if(n==10000000)
    {
        return 7;
    }
    if(n==100000000)
    {
        return 8;
    }
    if(n==1000000000)
    {
        return 9;
    }
    return 1;
}

static int32_t pwr(int16_t n)
{
    if(n==0)
    {
        return 1;
    }
    if(n==1)
    {
        return 10;
    }
    if(n==2)
    {
        return 100;
    }
    if(n==3)
    {
        return 1000;
    }
    if(n==4)
    {
        return 10000;
    }
    if(n==5)
    {
        return 100000;
    }
    if(n==6)
    {
        return 1000000;
    }
    if(n==7)
    {
        return 10000000;
    }
    if(n==8)
    {
        return 100000000;
    }
     if(n==9)
    {
        return 1000000000;
    }
    return 1;
}


static float32_t f_mul(float32_t a,float32_t b)
{
    return a*b;
}
static float32_t f_div(float32_t a,float32_t b)
{
    return a/b;
}
static const int32_t dis_range[][2]= { {    -99999,    999999},
       							 {         0,         9},
       							 {        -9,        99},
       							 {       -99,       999},
       							 {      -999,      9999},
       							 {     -9999,     99999},
       							 {    -99999,    999999},
       							 {   -999999,   9999999},
       							 {  -9999999,  99999999},
       							 { -99999999, 999999999}};
static int32_t get_float_disp_num(float32_t f,int16_t dis_width,uint8_t *dot)
{
    int32_t num=0;
    int16_t k;
    if(dis_width<2)
    {
        num=f;
        *dot=0;
        return num;
    }
    if(f<0)
    {
        dis_width-=1;
    }
    for(k=0;k<dis_width-1;k++)
    {
        if(fabs(f)<pwr(k+1))
        {
            num=f*pwr(dis_width-k-1);
            *dot=dis_width-k-1;
            break;
        }
    }
    if(k==dis_width-1)
    {
        num=f;
        *dot=0;
    }
    return num;
}

static int32_t get_float_disp_coded_num(float32_t u)//fix width:8
{
   int32_t num=0;
   float32_t f=fabs(u);
   if(u<0.0f)
   {
       num=num+10000000;
   }
   
   if((f)<0.001f)
   {
        num=num+(int32_t)(f*pwr(9))+9000000;
   }
   else if((f)<0.01f)
   {
        num=num+(int32_t)(f*pwr(8))+8000000;
   }
   else if((f)<0.1f)
   {
        num=num+(int32_t)(f*pwr(7))+7000000;
   }
   else if((f)<1.f)
   {
       num=num+(int32_t)(f*pwr(6))+6000000;
   }
   else if((f)<10.f)
   {
       num=num+(int32_t)(f*pwr(5))+5000000;
   }
   else if((f)<100.f)
   {
       num=num+(int32_t)(f*pwr(4))+4000000;
   }
   else if((f)<1000.f)
   {
       num=num+(int32_t)(f*pwr(3))+3000000;
   }
   else if((f)<10000.f)
   {
       num=num+(int32_t)(f*pwr(2))+2000000;
   }
   else if((f)<100000.f)
   {
       num=num+(int32_t)(f*pwr(1))+1000000;
   }
   else if((f)<1000000.f)
   {
       num=num+(int32_t)(f*pwr(0));
   }
   else 
   {
       num=0x7fffffff;//over range disp FFFFFF
   }
   
   return num;
}

static void calc_seg_value(uint8_t *dig, int16_t dis_width,int32_t num,int16_t isHideZero,int16_t reserved_num)
{
    int16_t i=0;
    if(dis_width==0)
    {
        dig[0]=0x0e;
        return;
    }
    if(num<dis_range[dis_width][0] || num>dis_range[dis_width][1])
    {
        for(i=0;i<dis_width;i++)
        {
            dig[i]=0x0f;
        }
        return;
    }
    
    if(num<0)
    {
        num=-num;
        dis_width-=1;
        dig[dis_width]=MD_HIDE_DISP-1;
    }
    for(i=0;i<dis_width;i++)
    {
        dig[i]=num/pwr(i)%10;
    }

    if(isHideZero)
    {
        hide_zero(dig+dis_width-1,dis_width, reserved_num);
    }
}

static void lcd_test(hum_comps_t *const this)
{
    if(this->count==0*6)
    {
        MD_DISPLAY_WRITE_D0_0(this->dig0_0);// D00 H  L 
    }
    if(this->count==1*6)
    {
        MD_DISPLAY_WRITE_D0_1(this->dig0_1);
    }
    if(this->count==2*6)
    {
        MD_DISPLAY_WRITE_D1_0(this->dig1_0);
    }
    if(this->count==3*6)
    {
        MD_DISPLAY_WRITE_D1_1(this->dig1_1);
    }
    if(this->count==4*6)
    {
        MD_DISPLAY_WRITE_D1_2(this->dig1_2);// D04 H  L 
    }
    if(this->count==5*6)
    {
        MD_DISPLAY_WRITE_D1_3(this->dig1_3);// D10 H  L  
    }
    if(this->count==6*6)
    {
        MD_DISPLAY_WRITE_D2_0(this->dig2_0);// D11 H  L  
    }
    if(this->count==7*6)
    {
        MD_DISPLAY_WRITE_D2_1(this->dig2_1);// D12 H  L  
    }
    if(this->count==8*6)
    {
        MD_DISPLAY_WRITE_D2_2(this->dig2_2);// D12 H  L  
    }
    if(this->count==9*6)
    {
        MD_DISPLAY_WRITE_D2_3(this->dig2_3);// D12 H  L  
    }
    if(this->count==10*6)
    {
        MD_DISPLAY_WRITE_D2_4(this->dig2_4);// D12 H  L  
    }
    if(this->count==11*6)
    {
        MD_DISPLAY_WRITE_D2_5(this->dig2_5);// D12 H  L  
    }
    if(this->count==12*6)
    {
        dis_all_unit();
    }
    if(this->count==13*6)
    {
        
        clr_lcd();
        MD_DISPLAY_WRITE_D2_4(MD_DIS_r);//R
        MD_DISPLAY_WRITE_D2_3(5);// S
        MD_DISPLAY_WRITE_D2_2(MD_DIS_t);// T
        MD_DISPLAY_WRITE_D2_1(MD_HIDE_DISP-1);//-
        MD_DISPLAY_WRITE_D2_0(systemComps.rst_code);//-
       
    }
   
}


/////////////////////////////////////mode enter and exit//////////////////
void enter_self_test_mode(void)
{
    hum_comps.current_mode=EM_SELF_TEST_MODE;
    hum_comps.dis_oper_mark._bit.cur0=0;
    hum_comps.dis_oper_mark._bit.cur1=0;
    hum_comps.dis_oper_mark._bit.cur2=0;
    clr_lcd();
}
void enter_normal_mode(uint8_t opt)
{
    hum_comps.current_mode=EM_NORMAL_MODE;
    mode_comps[hum_comps.current_mode].dis_option=opt;
    hum_comps.dis_oper_mark._bit.cur0=0;
    hum_comps.dis_oper_mark._bit.cur1=0;
    hum_comps.dis_oper_mark._bit.cur2=0;
    clr_lcd();
}

static void enter_default_mode(uint8_t opt)
{
   enter_normal_mode(opt);
}
// void enter_lora_mode(void)
// {
//     hum_comps.current_mode=EM_LORA_MODE;
//     mode_comps[hum_comps.current_mode].dis_option=0;
//     clr_lcd();
//     hum_comps.dis_oper_mark.All|=0x0000ff00;

//     hum_comps.dis_oper_mark._bit.cur0=0;
//     hum_comps.dis_oper_mark._bit.cur1=0;
//     hum_comps.dis_oper_mark._bit.cur2=0;

// }
// void enter_cal_modify_mode(void)
// {
//     hum_comps.current_mode=EM_CAL_MODIFY_MODE;
//     clr_lcd();
//     mode_comps[hum_comps.current_mode].dis_option=mode_comps[EM_CAL_QUERY_MODE].dis_option;
//     if(device_comps.cal_type==EM_CAL_PRESS)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=1;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_press_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_cal_param=1;
        
//     }
   
//     else if(device_comps.cal_type==EM_CAL_RES)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=1;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_temp_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_res_cal_param=1;
        
//     }
//     else if(device_comps.cal_type==EM_CAL_HIGH)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=1;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_cal_param=1;
        
//     }
  
// }

// void enter_cal_query_mode(void)
// {
//     hum_comps.current_mode=EM_CAL_QUERY_MODE;
//     clr_lcd();
//     mode_comps[hum_comps.current_mode].dis_option=0;
//     if(device_comps.cal_type==EM_CAL_PRESS)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=0;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_press_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_cal_param=1;
//     }
   
//     else if(device_comps.cal_type==EM_CAL_RES)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=0;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_temp_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_res_cal_param=1;
//     }
//     else if(device_comps.cal_type==EM_CAL_HIGH)
//     {
//         hum_comps.cursor_2=5;
//         hum_comps.cursor_2_count=2;
//         hum_comps.dis_oper_mark._bit.cur2=0;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_cal_param=1;
//     }
// }

void enter_param_query_mode(uint8_t opt)
{
    hum_comps.current_mode=EM_PARAM_QUERY_MODE;
    mode_comps[hum_comps.current_mode].dis_option=opt;
    hum_comps.cursor_2=5;
    hum_comps.cursor_2_count=2;
    hum_comps.dis_oper_mark._bit.cur2=0;
    hum_comps.dis_oper_mark._bit.refresh_param=1;
    clr_lcd();
}

void enter_param_modify_mode(uint8_t opt)
{
    hum_comps.current_mode=EM_PARAM_MODIFY_MODE;
    mode_comps[hum_comps.current_mode].dis_option=opt;
    hum_comps.cursor_2_count=0;
    hum_comps.dis_oper_mark._bit.cur2=1;
    hum_comps.cursor_2=5; 
}

static void enter_debug_mode(void)
{
    hum_comps.current_mode=EM_DEBUG_MODE;
    mode_comps[hum_comps.current_mode].dis_option=0;
    hum_comps.dis_oper_mark._bit.cur0=0;
    hum_comps.dis_oper_mark._bit.cur1=0;
    hum_comps.dis_oper_mark._bit.cur2=0;
    mode_comps[hum_comps.current_mode].display_tmr_s=300;
    clr_lcd();
}

void  enter_report_mode(void)
{
    hum_comps.current_mode=EM_REPORT_MODE;
    mode_comps[hum_comps.current_mode].dis_option=0;
    hum_comps.dis_oper_mark._bit.cur0=0;
    hum_comps.dis_oper_mark._bit.cur1=0;
    hum_comps.dis_oper_mark._bit.cur2=0;
    mode_comps[hum_comps.current_mode].display_tmr_s=0;
    clr_lcd();
}

static void enter_pawd_mode(void)
{
    hum_comps.current_mode=EM_PWD_MODE;
    hum_comps.dis_oper_mark._bit.cur0=0;
    hum_comps.dis_oper_mark._bit.cur1=0;
    hum_comps.dis_oper_mark._bit.cur2=1;
    hum_comps.dis_oper_mark._bit.dis2=0;
    hum_comps.dig2_0=0;
    hum_comps.dig2_1=0;
    hum_comps.dig2_2=0;
    hum_comps.dig2_3=0;
    hum_comps.dig2_4=0;
    hum_comps.dig2_5=0;
    hum_comps.cursor_2=5;
    hum_comps.dot2_pos=0;
    hum_comps.cursor_2_count=0;
    clr_lcd();  
}
// void enter_4g_mode(void)
// {
//     hum_comps.current_mode=EM_4G_MODE;
//     mode_comps[hum_comps.current_mode].dis_option=0;
//     clr_lcd();
//     hum_comps.dis_oper_mark.All|=0x0000ff00;
//     hum_comps.dis_oper_mark._bit.cur0=0;
//     hum_comps.dis_oper_mark._bit.cur1=0;
//     hum_comps.dis_oper_mark._bit.cur2=0; 
// }



static void on_s_key(void)
{
    mode_comps[hum_comps.current_mode].on_s_key();
}
static void on_m_key(void)
{
    mode_comps[hum_comps.current_mode].on_m_key();
}
static void on_j_key(void)
{
    mode_comps[hum_comps.current_mode].on_j_key();
}
static void on_long_s_key(void)
{
    mode_comps[hum_comps.current_mode].on_long_s_key();
}
static void on_long_m_key(void)
{
    mode_comps[hum_comps.current_mode].on_long_m_key();
}
static void on_long_j_key(void)
{
    mode_comps[hum_comps.current_mode].on_long_j_key();
}
static void on_long_s_and_j_key(void)
{
    mode_comps[hum_comps.current_mode].on_long_s_and_j_key();
}

static void normal_mode_on_s_key(void)
{
  
}
static void normal_mode_on_m_key(void)
{
    mode_comps[hum_comps.current_mode].dis_option++;
}

static void normal_mode_on_j_key(void)
{
 
}


static void normal_mode_on_long_m_key(void)
{
   enter_pawd_mode();
}
static void normal_mode_on_long_s_and_j_key(void)
{
    enter_debug_mode();
}

static void normal_mode_on_long_j_key (void)
{
   //ircComps.start();
}

static void debug_mode_on_s_key(void)
{
    
}
static void debug_mode_on_m_key(void)
{
    mode_comps[hum_comps.current_mode].dis_option++;
}
static void debug_mode_on_j_key(void)
{
    
}
static void debug_mode_on_long_m_key(void)
{


}
static void debug_mode_on_long_j_key(void)
{
    uint8_t opt = mode_comps[hum_comps.current_mode].dis_option;
    if(opt==1)
    {
        #if(MD_PRODUCT_NAME==MD_LORA)
            lora_comps.cfg_info_p->trigger_times=0;
            lora_comps.save_cfg_info(lora_comps.cfg_info_p,sizeof(lora_cfg_info_t));
        #elif(MD_PRODUCT_NAME==MD_4G)
            device_comps.report_param.trigger_times=0;
            device_comps.save_report_param(&device_comps.report_param,sizeof(device_comps.report_param));
        #endif  
    }
}
static void debug_mode_on_long_s_and_j_key(void)
{
    enter_default_mode(0);
}

static void pwd_mode_on_s_key(void)
{
    hum_comps.cursor_2+=5;
    hum_comps.cursor_2%=6;//4->3->2...>0
}
static void pwd_mode_on_m_key(void)
{
    uint32_t pwd = isNum(hum_comps.dig2_2) * 100 + isNum(hum_comps.dig2_1) * 10 + isNum(hum_comps.dig2_0);
    // if(pwd==235)
    // {
    //     if(hum_comps.dig2_5>3||hum_comps.dig2_5==2) //dig0_5 cal_type 0:press 1:pt100  2:deltaP 3:high
    //     {
    //         return;
    //     }
    //     if(hum_comps.dig2_5!=1&&hum_comps.dig2_5!=3)
    //     {
    //        if(hum_comps.dig2_4<3||hum_comps.dig2_4>5||hum_comps.dig2_3>1)//dig0_4 dot 3-5 dig0_3 unit 0Mpa,1Kpa
    //        {
    //           return;
    //        }
    //     }
    //     device_comps.cal_type=(cal_type_t)hum_comps.dig2_5;//0,press,1 pt100 2,deltaP 3,high
    //     if(device_comps.cal_type==EM_CAL_PRESS)
    //     {
    //         device_comps.calibration_param_bak.dot=hum_comps.dig2_4;
    //         device_comps.calibration_param_bak.unit=hum_comps.dig2_3;
    //     }
    //     else if(device_comps.cal_type==EM_CAL_RES)
    //     {
    //         device_comps.res_calibration_param_bak.dot=hum_comps.dig2_4;
    //         device_comps.res_calibration_param_bak.unit=hum_comps.dig2_3;
    //     }
    //      else if(device_comps.cal_type==EM_CAL_HIGH)
    //     {
    //         device_comps.high_calibration_param_bak.dot=hum_comps.dig2_4;
    //         device_comps.high_calibration_param_bak.unit=hum_comps.dig2_3;
    //     }
    //     enter_cal_query_mode();
    // }

    // else
    if (pwd == 237)
    {
        size_t is_password_valid = 1;
        if ((hum_comps.dig2_5 == 1) && (hum_comps.dig2_4 == 1) && (hum_comps.dig2_3 == 1))
        {
            device_comps.param_type = EM_PARAM_4G;
        }
        else if ((hum_comps.dig2_5 == 2) && (hum_comps.dig2_4 == 2) && (hum_comps.dig2_3 == 2))
        {
            device_comps.param_type = EM_PARAM_LORA;
        }
        else if ((hum_comps.dig2_5 == 0) && (hum_comps.dig2_4 == 0) && (hum_comps.dig2_3 == 0))
        {
            device_comps.param_type = EM_PARAM_RADAR;
        }
        else
        {
            is_password_valid = 0;
        }
        if (is_password_valid)
        {
            enter_param_query_mode(0);
        }
    }
    // else if(pwd==239)
    // {
    //         device_comps.clr_press();
    //     #if (MD_PRODUCT_NAME==MD_4G)
    //     {
    //       enter_4g_mode();
    //     }
    //     #elif (MD_PRODUCT_NAME==MD_LORA)
    //     {
    //         enter_lora_mode();
    //     }
    //     #endif
    // }
}
static void pwd_mode_on_j_key(void)
{
    *(&hum_comps.dig2_0+hum_comps.cursor_2)=(*(&hum_comps.dig2_0+hum_comps.cursor_2)+1)%10;
}

static void pwd_mode_on_long_m_key(void)
{
  enter_default_mode(0);
}

static void pwd_mode_on_long_s_and_j_key(void)
{

}


// static void cal_query_mode_on_s_key(void)
// {
  
//     enter_cal_modify_mode();
    
// }
// static void cal_query_mode_on_m_key(void)
// {
//     mode_comps[hum_comps.current_mode].dis_option++;
//     if(device_comps.cal_type==EM_CAL_PRESS)
//     {
//         mode_comps[hum_comps.current_mode].dis_option%=4;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_press_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_cal_param=1;
//     }
   
//     else if(device_comps.cal_type==EM_CAL_RES)
//     {
//         mode_comps[hum_comps.current_mode].dis_option%=2;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_temp_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_res_cal_param=1;
//     }
//      else if(device_comps.cal_type==EM_CAL_HIGH)
//     {
//         mode_comps[hum_comps.current_mode].dis_option%=2;
//         hum_comps.dis_oper_mark._bit.refresh_option=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_adc=1;
//         hum_comps.dis_oper_mark._bit.refresh_high_cal_param=1;
//     }
// }
// static void cal_query_mode_on_j_key(void)
// {
   
// }

// static void cal_query_mode_on_long_m_key(void)
// {
  
//   #if (MD_PRODUCT_NAME==MD_4G)
//   {
//       enter_4g_mode();
//   }
//   #elif (MD_PRODUCT_NAME==MD_LORA)
//    {
//         enter_lora_mode();
//    }
//   #elif (MD_PRODUCT_NAME==MD_NORMAL)
//   {
//         enter_normal_mode();
//   }
//   #endif
    
// }

// static void cal_modify_mode_on_s_key(void)
// {
//       hum_comps.cursor_2+=5;
//       hum_comps.cursor_2%=6;//4->3->2...>0
    
// }


// static void cal_modify_mode_on_m_key(void)
// {
//      int save_data_en=0;
//      int opt=mode_comps[hum_comps.current_mode].dis_option;
           
//     if(device_comps.cal_type==EM_CAL_PRESS)
//     {
//         if(device_comps.sw._bit.adc_stb)
//         {
//                 long num=get_line2_num();
//             save_data_en=1;
//             if(opt==3)
//             {
//                 device_comps.calibration_param.is_calibrated=1;
//             }
//             device_comps.calibration_param.x[mode_comps[hum_comps.current_mode].dis_option]=device_comps.ad1_ad2_average_result;
//             device_comps.calibration_param.y[mode_comps[hum_comps.current_mode].dis_option]=num;
// //			device_comps.calibration_param.t[mode_comps[hum_comps.current_mode].dis_option];
//             device_comps.calibration_param.dot=device_comps.calibration_param_bak.dot;
//             device_comps.calibration_param.unit=device_comps.calibration_param_bak.unit;
//             device_comps.calibration_param.cs=Check_Sum_5A(&device_comps.calibration_param, & device_comps.calibration_param.cs-(uint8_t *)&device_comps.calibration_param);
//             device_comps.save_calibration_param(&device_comps.calibration_param,sizeof(device_comps.calibration_param));
//             hum_comps.dis_oper_mark._bit.refresh_cal_param=1;
//             hum_comps.dis_oper_mark._bit.cur2=0;
//         }
//     }
//     else if(device_comps.cal_type==EM_CAL_RES)
//     {
//         if(device_comps.sw._bit.temp_adc_stb)
//         {
//                     long num=get_line2_num();
            
//             save_data_en=1;
//             if(opt==1)
//                  {
//                     device_comps.res_calibration_param.is_calibrated=1;
//                  }
//             device_comps.res_calibration_param.x[mode_comps[hum_comps.current_mode].dis_option]=device_comps.temp_p_temp_n_average_result;
//             device_comps.res_calibration_param.y[mode_comps[hum_comps.current_mode].dis_option]=num;
// //			device_comps.res_calibration_param.t[mode_comps[hum_comps.current_mode].dis_option];
//             device_comps.res_calibration_param.dot=device_comps.res_calibration_param_bak.dot;
//             device_comps.res_calibration_param.unit=device_comps.res_calibration_param_bak.unit;
//             device_comps.res_calibration_param.cs=Check_Sum_5A(&device_comps.res_calibration_param, & device_comps.res_calibration_param.cs-(uint8_t *)&device_comps.res_calibration_param);
//             device_comps.save_res_calibration_param(&device_comps.res_calibration_param,sizeof(device_comps.res_calibration_param));
//             hum_comps.dis_oper_mark._bit.refresh_res_cal_param=1;
//                 hum_comps.dis_oper_mark._bit.cur2=0;
//         }
//     }
//     else if(device_comps.cal_type==EM_CAL_HIGH)
//     {
//         if(device_comps.sw._bit.high_adc_stb)
//         {
//                        long num=get_line2_num();
//             save_data_en=1;
//             if(opt==1)
//             {
//                 device_comps.high_calibration_param.is_calibrated=1;
//             }
//             device_comps.high_calibration_param.x[mode_comps[hum_comps.current_mode].dis_option]= device_comps.high_p_high_n_average_result;
//             device_comps.high_calibration_param.y[mode_comps[hum_comps.current_mode].dis_option]=num;
// //			device_comps.high_calibration_param.t[mode_comps[hum_comps.current_mode].dis_option];
//             device_comps.high_calibration_param.dot=device_comps.high_calibration_param_bak.dot;
//             device_comps.high_calibration_param.unit=device_comps.high_calibration_param_bak.unit;
//             device_comps.high_calibration_param.cs=Check_Sum_5A(&device_comps.high_calibration_param, & device_comps.high_calibration_param.cs-(uint8_t *)&device_comps.high_calibration_param);
//             device_comps.save_high_calibration_param(&device_comps.high_calibration_param,sizeof(device_comps.high_calibration_param));
//             hum_comps.dis_oper_mark._bit.refresh_high_cal_param=1;
//             hum_comps.dis_oper_mark._bit.cur2=0;
//         }
//     }
//     if(save_data_en==1)
//     {
//         enter_cal_query_mode();
//         //hum_comps.current_mode=EM_CAL_QUERY_MODE;
//         mode_comps[hum_comps.current_mode].dis_option=mode_comps[EM_CAL_MODIFY_MODE].dis_option;
    
//     }
// }
// static void cal_modify_mode_on_j_key(void)
// {
//     *(&hum_comps.dig2_0+hum_comps.cursor_2)=(*(&hum_comps.dig2_0+hum_comps.cursor_2)+1)%10;
    
// }
// static void cal_modify_mode_on_long_s_key(void)
// {
  
//   #if (MD_PRODUCT_NAME==MD_4G)
//   {
//       enter_4g_mode();
//   }
//   #elif (MD_PRODUCT_NAME==MD_LORA)
//   {
//         enter_lora_mode();
//   }
//   #elif (MD_PRODUCT_NAME==MD_NORMAL)
//   {
//         enter_normal_mode();
//   }
//   #endif
  
// }
static void param_query_mode_on_s_key(void)
{
    enter_param_modify_mode(mode_comps[hum_comps.current_mode].dis_option);
}
static void param_query_mode_on_m_key(void)
{
    mode_comps[hum_comps.current_mode].dis_option++;
    hum_comps.dis_oper_mark._bit.refresh_param=1;
}

static void param_query_mode_on_long_m_key(void)
{
    enter_default_mode(0);
}


static void param_modify_mode_on_m_key(void)
{
     char *ptr;
     int32_t temp;
     uint8_t opt=mode_comps[hum_comps.current_mode].dis_option;
     int32_t  num=get_line2_num();
      enum
     {
        EM_NULL=0,
        EM_MODBUS,
        EM_LORA,
        EM_ACCESS,
        EM_REPORT,
        EM_COE_THRESHOLD_PARAM,
        EM_GPS,
        EM_RADAR,
        EM_SYSTEM_TIME
     }save_data_type=EM_NULL;
     if(device_comps.param_type==EM_PARAM_4G)
     {
         switch(opt)
         {
            case 0:   //ip
                ptr=strchr((char *)device_comps.access_param.ip,'.');
                ptr=strchr(ptr+1,'.');
                temp=strtol(ptr+1,&ptr,10);
                temp*=1000;
                temp+=strtol(ptr+1,&ptr,10);
                memset(device_comps.access_param.ip,0,sizeof(device_comps.access_param.ip));    
                sprintf(device_comps.access_param.ip,"%ld.",num/1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld.",num%1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld.",temp/1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld",temp%1000);
                save_data_type=EM_ACCESS;
                break;
            case 1:   
                temp=strtol((char *)device_comps.access_param.ip,&ptr,10);
                temp*=1000;
                temp+=strtol(ptr+1,&ptr,10);
                memset(device_comps.access_param.ip,0,sizeof(device_comps.access_param.ip));    
                sprintf(device_comps.access_param.ip,"%ld.",temp/1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld.",temp%1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld.",num/1000);
                sprintf(device_comps.access_param.ip+strlen(device_comps.access_param.ip),"%ld",num%1000);
                save_data_type=EM_ACCESS;
                break;
            case 2:    //port
                device_comps.access_param.port=num;
                save_data_type=EM_ACCESS;
                break;
            case 3:
                device_comps.report_param.u16Minute_Interval=num;
                device_comps.report_minute_interval_timer=0;
                save_data_type=EM_REPORT;
                break; 
            default:
                break; 
         }
    }
    else if(device_comps.param_type==EM_PARAM_LORA)
    {
        switch(opt)
        {
            case 0:
                lora_comps.cfg_info_p->freq=num;
                save_data_type=EM_LORA;
                break;
            case 1:
                lora_comps.cfg_info_p->nodeId=num;
                save_data_type=EM_LORA;
                break;
            case 2:
                lora_comps.cfg_info_p->netId=num;
                save_data_type=EM_LORA;
                break;
            default:
                break;
        }
    }
    else if(device_comps.param_type==EM_PARAM_RADAR)
    {
        switch(opt)
        {
            case 0:
                device_comps.radar_param.cal_param_mm=num;
                save_data_type=EM_RADAR;
                sci_comps.send_msg(SCI_FSM_RADAR_SET_CAL_PARAM,0,num);
                break;
            case 1:
                device_comps.radar_param.mounting_liquid_height_fix3dot_m=num;
                save_data_type=EM_RADAR;
                sci_comps.send_msg(SCI_FSM_RADAR_SET_MOUNTING_LIQUID_HEIGHT,0,num);
                break;
            case 2:
                device_comps.radar_param.mounting_height_fix3dot_m=num;
                save_data_type=EM_RADAR;
                sci_comps.send_msg(SCI_FSM_RADAR_SET_MOUNTING_HEIGHT,0,num);
                break;
            case 3:
                device_comps.radar_param.sample_interval_s=num;
                save_data_type=EM_RADAR;
                break;
            case 4:
                device_comps.radar_param.height_display_type=num;
                save_data_type=EM_RADAR;
                break;    
            default:
                break;
        }
    }    
    if(save_data_type==EM_NULL)
    {
        return;
    }
    switch(save_data_type)
    {
        // case EM_MODBUS:
        //     modbusComps.save_param(modbusComps.param_pt,sizeof(modbus_param_t));
        //     break;
        case EM_LORA:
            lora_comps.save_cfg_info(lora_comps.cfg_info_p,sizeof(lora_cfg_info_t));
            lora_comps.sw._bit.is_update_lora_param_to_module=1;
            break;
        case EM_ACCESS:
            device_comps.access_param.cs=Check_Sum_5A(&device_comps.access_param, &device_comps.access_param.cs-(uint8_t *)&device_comps.access_param);
            device_comps.save_access_param(&device_comps.access_param,sizeof(device_comps.access_param));
            break;
        case EM_REPORT:
            device_comps.report_minute_interval_timer=0;
            device_comps.report_param.cs=Check_Sum_5A(&device_comps.report_param, & device_comps.report_param.cs-(uint8_t *)&device_comps.report_param);
            device_comps.save_report_param(&device_comps.report_param,sizeof(device_comps.report_param));
            break;
        case EM_COE_THRESHOLD_PARAM:
            device_comps.coe_threshold_param.cs=Check_Sum_5A(&device_comps.coe_threshold_param, &device_comps.coe_threshold_param.cs-(uint8_t *)&device_comps.coe_threshold_param);
            device_comps.save_coe_threshold_param(&device_comps.coe_threshold_param,sizeof(device_comps.coe_threshold_param));
            break;
        case EM_RADAR:
            device_comps.radar_param.cs=Check_Sum_5A(&device_comps.radar_param, &device_comps.radar_param.cs-(uint8_t *)&device_comps.radar_param);
            device_comps.save_radar_param(&device_comps.radar_param,sizeof(device_comps.radar_param));
            break;    
        // case EM_GPS:
        //     device_comps.gps.cs=Check_Sum_5A(&device_comps.gps, &device_comps.gps.cs-(uint8_t *)&device_comps.gps);
        // 	device_comps.save_gps_param(&device_comps.gps,sizeof(device_comps.gps));
        //     break;
    //    case EM_SYSTEM_TIME:
    //         device_comps.system_time.cs=Check_Sum_5A(&device_comps.system_time, &device_comps.system_time.cs-(uint8_t *)&device_comps.system_time);
    //         device_comps.save_system_time(&device_comps.system_time,sizeof(device_comps.system_time));
    //         device_comps.set_system_time(&device_comps.system_time.time);
    //         ertc_comps.write_broken_time(&device_comps.system_time.time);    
     	default:
                break;
    }
    enter_param_query_mode(opt);
}

static void param_modify_mode_on_s_key(void)
{
    hum_comps.cursor_2+=5;
    hum_comps.cursor_2%=6;   //5->4->3->2...>0*/
}
static void param_modify_mode_on_j_key(void)
{
    int opt=mode_comps[hum_comps.current_mode].dis_option;
    *(&hum_comps.dig2_0+hum_comps.cursor_2)=(*(&hum_comps.dig2_0+hum_comps.cursor_2)+1)%10;
}

static void param_modify_mode_on_long_s_key(void)
{
    enter_default_mode(0);
}
//////////////START DISPLAY///////////////////////////////

static void do_cursor2_count(int16_t times)
{
    hum_comps.cursor_2_count++;
    if(hum_comps.cursor_2_count>times)
    {
       hum_comps.cursor_2_count=0;
       hum_comps.dis_oper_mark._bit.dis2=!hum_comps.dis_oper_mark._bit.dis2;
    }
}

void  display_opt(int opt)
{
   if(opt>9)
   {
        hum_comps.dig0_1=opt/10%10;
        hum_comps.dig0_0=opt%10;
   }
   else
   {
        hum_comps.dig0_0=MD_HIDE_DISP;
        hum_comps.dig0_1=opt%10;
   }
    hum_comps.dot0_pos=0;
   // calc_seg_value(&hum_comps.dig0_0,2,opt,1,hum_comps.dot0_pos+1);
    display_line0_data();
}

static void display_invalid_data(void)
{
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    hum_comps.dig2_0 = MD_HIDE_DISP - 1;
    hum_comps.dig2_1 = MD_HIDE_DISP - 1;
    hum_comps.dig2_2 = MD_HIDE_DISP - 1;
    hum_comps.dig2_3 = MD_HIDE_DISP - 1;
    hum_comps.dig2_4 = MD_HIDE_DISP - 1;
    hum_comps.dig2_5 = MD_HIDE_DISP - 1;
    display_line2_data();
}

static void display_height(int32_t num,uint8_t dot_pos)
{
    hum_comps.dot2_pos = dot_pos;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 1, hum_comps.dot2_pos + 1);
    hide_line2_all_unit();
    MD_DIS_T7_M;
    display_line2_data();
}


static void display_measure_height(uint8_t opt,uint8_t height_display_type)
{
    if(sci_comps.periph.RADAR.sw._bit.is_get_measure_data_timeout)
    {
        display_invalid_data();
    }
    else
    {
        int32_t num;
        switch(opt)
        {
            case 0:
                if(height_display_type == 0)
                {
                    num=(int32_t)(sci_comps.periph.RADAR.measure_data.current_empty_height_m*1000);
                }
                else
                {
                    num=(int32_t)(sci_comps.periph.RADAR.measure_data.current_liquid_level_m*1000);
                }
                break;
            case 1:
                if(height_display_type == 0)
                {
                    num=(int32_t)(sci_comps.periph.RADAR.measure_data.current_liquid_level_m*1000);
                }
                else
                {
                    num=(int32_t)(sci_comps.periph.RADAR.measure_data.current_empty_height_m*1000);
                }
                break;
            default:
                break;
        }
        display_height(num,3);
    }
}

static void display_volume(int32_t data)
{
    int32_t num;
    num = data;
    hum_comps.dot2_pos=3;// 0.000
    calc_seg_value(&hum_comps.dig2_0,6,num,1,hum_comps.dot2_pos+1);
    hide_line2_all_unit();
    display_line2_data();
    
}
static void display_bottom_s(int32_t data)
{
    int32_t num;
    num = data;
    hum_comps.dot2_pos=3;// 0.000
    calc_seg_value(&hum_comps.dig2_0,6,num,1,hum_comps.dot2_pos+1);
    hide_line2_all_unit();
    display_line2_data();
}


void display_temp(int32_t data)//refresh temperature
{
    int32_t num;
    num = data;
    hum_comps.dot2_pos = 1;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 1, hum_comps.dot2_pos + 1);
    hide_line2_all_unit();
    MD_DIS_T6_CELSIUS;
    display_line2_data();
}

static void report_mode_display_ip(uint8_t opt)
{
    size_t flag;
    if (netComps.net_info.currentIP_No < 2)
    {
        if (netComps.St._bit.ResolvedIP)
        {
            flag = 1; // fill ip
        }
        else
        {
            flag = 2; // fill __
        }
    }
    else // no set ip
    {
        flag = 0; // fill 0
    }

    switch (opt)
    {
    case 0:
        if (flag == 1)
        {
            hum_comps.dig3_0 = netComps.net_info.ResolvedIP[2] & 0x0f;
            hum_comps.dig3_1 = (netComps.net_info.ResolvedIP[2] >> 4) & 0x0f;
            hum_comps.dig3_2 = netComps.net_info.ResolvedIP[1] & 0x0f;
            hum_comps.dig3_3 = (netComps.net_info.ResolvedIP[1] >> 4) & 0x0f;
            hum_comps.dig3_4 = netComps.net_info.ResolvedIP[0] & 0x0f;
            hum_comps.dig3_5 = (netComps.net_info.ResolvedIP[0] >> 4) & 0x0f;
            hum_comps.dot3_pos = 2; //
        }
        else if (flag == 2)
        {
            hum_comps.dig3_0 = hum_comps.dig3_1 = hum_comps.dig3_2 = MD_DIS__;
            hum_comps.dig3_3 = hum_comps.dig3_4 = hum_comps.dig3_5 = MD_DIS__;
            hum_comps.dot3_pos = 2; //
        }
        else // no set ip
        {
            hum_comps.dig3_0 = MD_DIS_p;
            hum_comps.dig3_1 = 0x01;
            hum_comps.dig3_2 = MD_DIS_o;
            hum_comps.dig3_3 = MD_DIS_n;
            hum_comps.dig3_4 = hum_comps.dig3_5 = MD_HIDE_DISP;
            hum_comps.dot3_pos = 2; //
        }
        break;

    case 1:
        if (flag == 1)
        {
            unsigned int port = 0;
            if (netComps.net_info.currentIP_No == EM_IP0)
            {
                port = device_comps.access_param.port;
            }
            else if (netComps.net_info.currentIP_No == EM_IP1)
            {
                port = device_comps.access_param.port1;
            }

            hum_comps.dig3_0 = port & 0x0f;
            hum_comps.dig3_1 = (port >> 4) & 0x0f;
            ;
            hum_comps.dig3_2 = (port >> 8) & 0x0f;
            hum_comps.dig3_3 = (port >> 12) & 0x0f;
            hum_comps.dig3_4 = netComps.net_info.ResolvedIP[3] & 0x0f;
            hum_comps.dig3_5 = (netComps.net_info.ResolvedIP[3] >> 4) & 0x0f;
            hum_comps.dot3_pos = 0;
        }
        else if (flag == 2)
        {
            hum_comps.dig3_0 = hum_comps.dig3_1 = hum_comps.dig3_2 = MD_DIS__;
            hum_comps.dig3_3 = hum_comps.dig3_4 = hum_comps.dig3_5 = MD_DIS__;
            hum_comps.dot3_pos = 0; //
        }
        else // no set ip
        {
            hum_comps.dig3_0 = hum_comps.dig3_1 = hum_comps.dig3_2 = MD_HIDE_DISP - 1;
            hum_comps.dig3_3 = hum_comps.dig3_4 = hum_comps.dig3_5 = MD_HIDE_DISP - 1;
            hum_comps.dot3_pos = 0; //
        }
        break;

    default:
        break;
    }
    hum_comps.dis_oper_mark._bit.cur3 = 0;
    display_line3_data();
}

static void display_current_date(void)
{
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    hum_comps.dig2_0 = device_comps.system_time.time.day & 0x0f;
    hum_comps.dig2_1 = device_comps.system_time.time.day >> 4;
    hum_comps.dig2_2 = device_comps.system_time.time.month & 0x0f;
    hum_comps.dig2_3 = device_comps.system_time.time.month >> 4;
    hum_comps.dig2_4 = device_comps.system_time.time.year & 0x0f;
    hum_comps.dig2_5 = device_comps.system_time.time.year >> 4;
    display_line2_data();
    MD_DIS_P6_DIG2_4_DOT;
    MD_DIS_P8_DIG2_2_DOT;
}

static void display_current_time(void)
{
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    hum_comps.dig2_0 = device_comps.system_time.time.sec & 0x0f;
    hum_comps.dig2_1 = device_comps.system_time.time.sec >> 4;
    hum_comps.dig2_2 = device_comps.system_time.time.min & 0x0f;
    hum_comps.dig2_3 = device_comps.system_time.time.min >> 4;
    hum_comps.dig2_4 = device_comps.system_time.time.hour & 0x0f;
    hum_comps.dig2_5 = device_comps.system_time.time.hour >> 4;
    display_line2_data();
    MD_DIS_COL;
}
static void display_4G_ipH_addr(void)
{
    int32_t num;
    char *ptsz;
    hide_line2_all_unit();
    num = strtol((char *)&device_comps.access_param.ip, &ptsz, 10);
    num *= 1000;
    num = num + strtol(ptsz + 1, &ptsz, 10);
    hum_comps.dot2_pos = 3;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_4G_ipL_addr(void)
{
    int32_t num;
    char *ptsz;
    hide_line2_all_unit();
    ptsz = strchr((char *)&device_comps.access_param.ip, '.');
    ptsz = strchr(ptsz + 1, '.');
    num = strtol(ptsz + 1, &ptsz, 10);
    num *= 1000;
    num = num + strtol(ptsz + 1, &ptsz, 10);
    hum_comps.dot2_pos = 3;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_4G_port(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_modbus_addr(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
    
}
static void  display_soft_ver(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 1;
    hum_comps.dig2_0 = num % 10;
    hum_comps.dig2_1 = num / 10 % 10;
    hum_comps.dig2_2 = MD_HIDE_DISP - 1;
    hum_comps.dig2_3 = 0x0f;
    hum_comps.dig2_4 = MD_HIDE_DISP;
    hum_comps.dig2_5 = MD_HIDE_DISP;
    display_line2_data(); //
}



static void display_device_addrH(void)
{
    hide_line2_all_unit();
    hum_comps.dot2_pos=0;
    hum_comps.dig2_0=device_comps.device_addr.addr[4]&0x0f;
    hum_comps.dig2_1=device_comps.device_addr.addr[4]>>4;
    hum_comps.dig2_2=device_comps.device_addr.addr[3]&0x0f;
    hum_comps.dig2_3=device_comps.device_addr.addr[3]>>4;
    hum_comps.dig2_4=device_comps.device_addr.addr[2]&0x0f;
    hum_comps.dig2_5=device_comps.device_addr.addr[2]>>4;
    display_line2_data();    // 
 }
 static void display_device_addrL(void)
 {
    hide_line2_all_unit();
    hum_comps.dot2_pos=0;
    hum_comps.dig2_0=device_comps.device_addr.addr[6]&0x0f;
    hum_comps.dig2_1=device_comps.device_addr.addr[6]>>4;
    hum_comps.dig2_2=device_comps.device_addr.addr[5]&0x0f;
    hum_comps.dig2_3=device_comps.device_addr.addr[5]>>4;
    hum_comps.dig2_4=MD_HIDE_DISP;
    hum_comps.dig2_5=MD_HIDE_DISP;
    display_line2_data();    // 
}
static void display_lora_freq(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_lora_netId(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_lora_nodeIdH(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}
static void display_lora_nodeIdL(int32_t data)
{
    int32_t num;
    num = data;
    hide_line2_all_unit();
    hum_comps.dot2_pos = 0;
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}

static void normal_mode_no_iot_product_display(uint8_t opt)
{
    switch (opt)
    {
        case 0:
            display_soft_ver(MD_FL_VERSION);
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
    }
}

static void normal_mode_4G_product_display(uint8_t opt)
{
    display_opt(opt);
   
    switch (opt)
    {
        case 0:
            display_soft_ver(MD_FL_VERSION);
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
    }
}

static void normal_mode_Lora_product_display(uint8_t opt)
{
    display_opt(opt);
   
    switch (opt)
    {
        case 0:
        case 1:
            display_measure_height(opt,device_comps.radar_param.height_display_type);
            break;
        case 2:
            display_height(device_comps.radar_param.mounting_height_fix3dot_m,3);
            break;
        case 3:
            display_lora_freq(lora_comps.cfg_info_p->freq);
            break;
        case 4:
            display_lora_netId(lora_comps.cfg_info_p->netId);
            break;
        case 5:
            display_lora_nodeIdH((int32_t)((uint32_t)lora_comps.cfg_info_p->nodeId >> 16));
            break;
        case 6:
            display_lora_nodeIdL((int32_t)((uint32_t)lora_comps.cfg_info_p->nodeId & 0xFFFF));
            break;
        case 7: // refresh version
            display_soft_ver(MD_FL_VERSION);
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
    }
}
static void  display_special(void)
{
    if(ircComps.sw._bit.runing || lora_comps.sw._bit.running || sf_comps.forwarder_enable)
    {
        MD_DIS_T1_COMMUNICATION;
    }
    else
    {
        MD_HIDE_T1_COMMUNICATION;
    }
    if(lora_comps.display_rssi_tmr_s>1)
    {
        if(lora_comps.packageRssi<MD_ELORA_RSSI_104DBM)      { MD_DIS_N1_CSQ;MD_HIDE_N2_CSQ;MD_HIDE_N3_CSQ;MD_HIDE_N4_CSQ;}
        else if(lora_comps.packageRssi<MD_ELORA_RSSI_94DBM) { MD_DIS_N1_CSQ;MD_DIS_N2_CSQ ;MD_HIDE_N3_CSQ;MD_HIDE_N4_CSQ;}
        else if(lora_comps.packageRssi<MD_ELORA_RSSI_84DBM) { MD_DIS_N1_CSQ;MD_DIS_N2_CSQ ;MD_DIS_N3_CSQ ;MD_HIDE_N4_CSQ;}
        else                               { MD_DIS_N1_CSQ;MD_DIS_N2_CSQ ;MD_DIS_N3_CSQ ;MD_DIS_N4_CSQ ;}
     }
    else if (lora_comps.display_rssi_tmr_s==1)
    {
         MD_HIDE_N1_CSQ;MD_HIDE_N2_CSQ;MD_HIDE_N3_CSQ;MD_HIDE_N4_CSQ;
    }

    if((netComps.St._bit.running)&&(netComps.disCode>=EM_DIS_SEARCH_NET))
    {
        if(netComps.net_info.Csq<7)
        {
            MD_DIS_N1_CSQ;
            MD_HIDE_N2_CSQ;
            MD_HIDE_N3_CSQ;
            MD_HIDE_N4_CSQ;
        }
        else if(netComps.net_info.Csq<15)
        {
            MD_DIS_N1_CSQ;
            MD_DIS_N2_CSQ;
            MD_HIDE_N3_CSQ;
            MD_HIDE_N4_CSQ;
        }
        else if(netComps.net_info.Csq<22)
        {
            MD_DIS_N1_CSQ;
            MD_DIS_N2_CSQ;
            MD_DIS_N3_CSQ;
            MD_HIDE_N4_CSQ;
        }
        else if(netComps.net_info.Csq<32)
        {
            MD_DIS_N1_CSQ;
            MD_DIS_N2_CSQ;
            MD_DIS_N3_CSQ;
            MD_DIS_N4_CSQ;
        }
        else
        {
            MD_HIDE_N1_CSQ;
            MD_HIDE_N2_CSQ;
            MD_HIDE_N3_CSQ;
            MD_HIDE_N4_CSQ;
        }
    }
  if(hum_comps.dis_oper_mark._bit.refresh_batt_symbol)
  {
      hum_comps.dis_oper_mark._bit.refresh_batt_symbol=0; 
       #if(MD_DEVICE_BATTERY_VOLTAGE ==MD_3_6V)
       {
            if(device_comps.battery_voltage<31)
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_HIDE_D2_BAT;
                MD_HIDE_D3_BAT;
                
            }
            else if(device_comps.battery_voltage<33)
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_DIS_D3_BAT;
                MD_HIDE_D2_BAT;
                
            }
            else 
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_DIS_D3_BAT;
                MD_DIS_D2_BAT;
            }
       }
       #elif(MD_DEVICE_BATTERY_VOLTAGE ==MD_4_5V)
       {
            if(device_comps.battery_voltage<33)
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_HIDE_D2_BAT;
                MD_HIDE_D3_BAT;
                
            }
            else if(device_comps.battery_voltage<38)
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_DIS_D3_BAT;
                MD_HIDE_D2_BAT;
                
            }
            else 
            {
                MD_DIS_D1_BAT;
                MD_DIS_D4_BAT;
                MD_DIS_D3_BAT;
                MD_DIS_D2_BAT;
            }
        }
        #endif
    }
}


static void normal_mode_display(uint8_t opt)
{
#if(MD_PRODUCT_NAME == MD_NO_IOT)
    normal_mode_no_iot_product_display(opt);
#elif(MD_PRODUCT_NAME == MD_4G)
    normal_mode_4G_product_display(opt);
#else
    normal_mode_Lora_product_display(opt);
#endif
}
static void debug_mode_display(uint8_t opt)
{
    int32_t num = 0;
    display_opt(opt);
    hide_line2_all_unit();
    switch (opt)
    {
      #define MD_DIS_OFFSET 0
        case MD_DIS_OFFSET:
            if(sci_comps.periph.RADAR.sw._bit.is_get_measure_data_timeout)
            {
                display_invalid_data();
                return;
            }
            // num=device_comps.ntc_temp;
            // hum_comps.dot2_pos = 1;
            num = (int32_t)(sci_comps.periph.RADAR.measure_data.current_empty_height_m * 1000);
            hum_comps.dot2_pos = 3;
            MD_DIS_T7_M;
            break;
        // case MD_DIS_OFFSET + 1:
        //     num = device_comps.battery_voltage;
        //     hum_comps.dot2_pos = 1;
        //     break;
        case MD_DIS_OFFSET + 1:
          #if(MD_PRODUCT_NAME == MD_4G)
            num = device_comps.report_param.triggerTimes;
          #elif(MD_PRODUCT_NAME == MD_LORA)
            num = lora_comps.cfg_info_p->trigger_times;
          #else
            num = 0;
          #endif
            hum_comps.dot2_pos = 0;
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
      #undef MD_DIS_OFFSET
    }
    calc_seg_value(&hum_comps.dig2_0, 6, num,1,hum_comps.dot2_pos+1);
    display_line2_data();
}

static void pwd_mode_display(uint8_t opt)
{
    if( hum_comps.dis_oper_mark._bit.cur2)
    {
        do_cursor2_count(3);
    }
     display_line2_data();
}

static void param_query_mode_display(uint8_t opt)
{
    int32_t num = 0;
    display_opt(opt);
    hide_line2_all_unit();
    if (device_comps.param_type == EM_PARAM_RADAR)
    {
       switch(opt)
        {
            case 0:
                num = device_comps.radar_param.cal_param_mm;
                hum_comps.dot2_pos = 3;
                MD_DIS_T7_M;
                break;
            case 1:
                num = device_comps.radar_param.mounting_liquid_height_fix3dot_m;
                hum_comps.dot2_pos = 3;
                MD_DIS_T7_M;
                break;
            case 2:
                num = device_comps.radar_param.mounting_height_fix3dot_m;
                hum_comps.dot2_pos = 3;
                MD_DIS_T7_M;
                break;
            case 3:
                num = device_comps.radar_param.sample_interval_s;
                hum_comps.dot2_pos = 0;
                break;
            case 4:
                num = device_comps.radar_param.height_display_type;
                hum_comps.dot2_pos = 0;
                break;       
            default:
                mode_comps[hum_comps.current_mode].dis_option = 0;
                return;
        }
    }
    else if (device_comps.param_type == EM_PARAM_LORA)
    {
        switch (opt)
        {
        case 0:
            hum_comps.dot2_pos = 0;
            num = lora_comps.cfg_info_p->freq;
            break;
        case 1:
            hum_comps.dot2_pos = 0;
            num = lora_comps.cfg_info_p->nodeId & 0xff;
            break;
        case 2:
            hum_comps.dot2_pos = 0;
            num = lora_comps.cfg_info_p->netId & 0xff;
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
        }
    }
    else if (device_comps.param_type == EM_PARAM_4G)
    {
        char *ptsz;
        switch (opt)
        {
        case 0: //
            num = strtol((char *)&device_comps.access_param.ip, &ptsz, 10);
            num *= 1000;
            num = num + strtol(ptsz + 1, &ptsz, 10);
            hum_comps.dot2_pos = 3;
            break;
        case 1:
            ptsz = strchr((char *)&device_comps.access_param.ip, '.');
            ptsz = strchr(ptsz + 1, '.');
            num = strtol(ptsz + 1, &ptsz, 10);
            num *= 1000;
            num = num + strtol(ptsz + 1, &ptsz, 10);
            hum_comps.dot2_pos = 3;
            break;
        case 2:
            num = (long)device_comps.access_param.port;
            hum_comps.dot2_pos = 0;
            break;
        case 3:
            num = device_comps.report_param.u16Minute_Interval;
            hum_comps.dot2_pos = 0;
            break;
        default:
            mode_comps[hum_comps.current_mode].dis_option = 0;
            return;
        }
    }
    calc_seg_value(&hum_comps.dig2_0, 6, num, 0, hum_comps.dot2_pos + 1);
    display_line2_data();
}

static void param_modify_mode_display(uint8_t opt)
{
    display_opt(opt);
    do_cursor2_count(3);
    display_line2_data();
}

static void self_test_mode_display(uint8_t opt)
{
    hum_comps.dig2_0 = !!device_comps.sw._bit.e2prom_driver_err;
    hum_comps.dig2_1 = !!0;
    hum_comps.dig2_2 = !!device_comps.sw._bit.lora_module_err;
    hum_comps.dig2_3 = 0;
    hum_comps.dig2_4 = !!device_comps.sw._bit.rtc_module_err;
    hum_comps.dig2_5 = 0x0e;
    hum_comps.dot2_pos = 0; //
    display_line2_data();
}

static void report_mode_display(unsigned char opt)
{
   mode_comps[hum_comps.current_mode].display_tmr_s++;
   if(mode_comps[hum_comps.current_mode].display_tmr_s>=60)
   {
       mode_comps[hum_comps.current_mode].dis_option++;
       mode_comps[hum_comps.current_mode].dis_option%=2;
       mode_comps[hum_comps.current_mode].display_tmr_s=0;
   }
   report_mode_display_ip(opt);
   
     switch(netComps.disCode)
     {
        case EM_DIS_ACT://---act
            hum_comps.dis_oper_mark._bit.cur2=0;
            hum_comps.dig2_0=0x0A;;
            hum_comps.dig2_1=*protocolComps.event_index_pt%10;
            hum_comps.dig2_2=*protocolComps.event_index_pt/10%10;
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
            display_line2_data();
            break;
        
        case EM_DIS_OFF:// suc   or fal
            hum_comps.dis_oper_mark._bit.cur2=0;
            if(protocolComps.sw._bit.dataPushYet&&protocolComps.sw._bit.dataPushYet1)
            {
                hum_comps.dig2_0=0x0c;
                hum_comps.dig2_1=MD_DIS_U;
                hum_comps.dig2_2=5;//s
                hum_comps.dig2_3=0x0c;
                hum_comps.dig2_4=MD_DIS_U;
                hum_comps.dig2_5=5;
                hum_comps.dot2_pos=0;
                
            }
            else if(!protocolComps.sw._bit.dataPushYet && !protocolComps.sw._bit.dataPushYet1)
            {
                hum_comps.dig2_0=0x01;
                hum_comps.dig2_1=0x0a;
                hum_comps.dig2_2=0x0f;//
                hum_comps.dig2_3=0x01;
                hum_comps.dig2_4=0x0a;
                hum_comps.dig2_5=0x0f;
                hum_comps.dot2_pos=0;
            }
            else if(protocolComps.sw._bit.dataPushYet&& !protocolComps.sw._bit.dataPushYet1)
            {
               hum_comps.dig2_0=0x0c;
                hum_comps.dig2_1=MD_DIS_U;
                hum_comps.dig2_2=5;//s
                hum_comps.dig2_3=0x01;
                hum_comps.dig2_4=0x0a;
                hum_comps.dig2_5=0x0f;
                hum_comps.dot2_pos=0;
                
                

            }
            else if(!protocolComps.sw._bit.dataPushYet&& protocolComps.sw._bit.dataPushYet1)
            {
                hum_comps.dig2_0=0x01;
                hum_comps.dig2_1=0x0a;
                hum_comps.dig2_2=0x0f;//s
                hum_comps.dig2_3=0x0c;
                hum_comps.dig2_4=MD_DIS_U;
                hum_comps.dig2_5=5;
                hum_comps.dot2_pos=0;
            }
           display_line2_data();
            break;

       case EM_DIS_GPS_STATUS:
            hum_comps.dig2_0=5;;
            hum_comps.dig2_1=MD_DIS_p;
            hum_comps.dig2_2=MD_DIS_G;
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
            if(!device_comps.gps.sw._bit.isLocSuc) 
            {
                hum_comps.dis_oper_mark._bit.cur2=1;
            }
            else 
            {
                hum_comps.dis_oper_mark._bit.cur2=0;
            }
            hum_comps.cursor_2=0;
            hum_comps.cursor_2_count++;
            if(hum_comps.cursor_2_count>5)
            {
                hum_comps.cursor_2_count=0;
                if(hum_comps.dis_oper_mark._bit.dis2)
                {
                    hum_comps.dis_oper_mark._bit.dis2=0;
                    
                }
                else
                {
                   hum_comps.dis_oper_mark._bit.dis2=1;
                }
            }
            
            display_line2_data();
            break;
        case EM_DIS_SEARCH_NET:
            hum_comps.dis_oper_mark._bit.cur2=0;
            hum_comps.dig2_0=netComps.net_info.Csq%10;
            hum_comps.dig2_1=netComps.net_info.Csq/10%10;
            hum_comps.dig2_2=MD_DIS_r;
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
           
            display_line2_data();
            break;
        
        case EM_DIS_REGISTER_NET:
            hum_comps.dig2_0=MD_DIS__;;
            hum_comps.dig2_1=MD_DIS_G;
            if(strstr(netComps.net_info.band,"LTE"))
            {
                hum_comps.dig2_2=4;
            }
            else 
            {
                hum_comps.dig2_2=2;
            }
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
             
            hum_comps.dis_oper_mark._bit.cur2=1;
            hum_comps.cursor_2=0;
            hum_comps.cursor_2_count++;
            if(hum_comps.cursor_2_count>9)
            {
                hum_comps.cursor_2_count=0;
                if(hum_comps.dis_oper_mark._bit.dis2)
                {
                    hum_comps.dis_oper_mark._bit.dis2=0;
                    
                }
                else
                {
                   hum_comps.dis_oper_mark._bit.dis2=1;
                }
            }
            
            display_line2_data();
        
			break;
        case EM_DIS_SEND://send
            hum_comps.dis_oper_mark._bit.cur2=0;
            hum_comps.dig2_0=5;//s
            hum_comps.dig2_1=MD_DIS_G;
            if(strstr(netComps.net_info.band,"LTE"))
            {
                hum_comps.dig2_2=4;
            }
            else 
            {
                hum_comps.dig2_2=2;
            }
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
            display_line2_data();
            break;
        case EM_DIS_RECV://rece
            hum_comps.dis_oper_mark._bit.cur2=0;
            hum_comps.dig2_0=MD_DIS_r;//R
            hum_comps.dig2_1=MD_DIS_G;
            if(strstr(netComps.net_info.band,"LTE"))
            {
                hum_comps.dig2_2=4;
            }
            else 
            {
                hum_comps.dig2_2=2;
            }
            hum_comps.dig2_3=MD_HIDE_DISP-1;
            hum_comps.dig2_4=*netComps.run_st%10;
            hum_comps.dig2_5=*netComps.run_st/10%10;
            hum_comps.dot2_pos=0;
            display_line2_data();
            break;
    }

}

// return low level key_value
static key_type_t get_key(hum_comps_t *const this)
{
    static int16_t key_delay_count;
    static int16_t current_key;
    static int16_t last_key_type; // 0 short 1 int32_t
    static int16_t last_key;
    static int16_t init_once = 1;
    int16_t key_value;
    key_type_t key_type;
    key_type = EM_NO_KEY;
    MD_KEY_VDD_ENABLE;
    delay_us(1);
    key_value = (MD_KEY_DATA & MD_KEY_MASK);
    MD_KEY_VDD_DISABLE;

    if (init_once)
    {
        key_delay_count = 0;
        current_key = key_value;
        last_key_type = EM_SHORT_KEY;
        init_once = 0;
        return key_type;
    }
    if (key_value != current_key)
    {
        //if(key_delay_count==83)
        //{
        //    key_delay_count=0;
        //}
        //else
        {
            last_key = current_key;
            key_delay_count = 83;
        }
        current_key = key_value;
    }
    else
    {
        if (key_delay_count > 0)
        {
            key_delay_count--;
            if (key_delay_count == 82)
            {
                if (last_key_type == EM_SHORT_KEY)
                {
                    this->up_key = (current_key ^ last_key) & current_key & MD_KEY_MASK; // bit=1  up
                                                                                         // this->up_key=current_key & MD_KEY_MASK;
                }
                else
                {
                    this->up_key = 0; // ignore up key
                }
                this->down_key = (~(current_key ^ last_key) | current_key) & MD_KEY_MASK; // bit==0 down
                // this->down_key=current_key & MD_KEY_MASK;
                key_type = EM_SHORT_KEY;
                last_key_type = EM_SHORT_KEY;
            }
            else if (key_delay_count == 23)
            {
                this->up_key = current_key & MD_KEY_MASK;   // bit=1  up
                this->down_key = current_key & MD_KEY_MASK; // bit==0 down
                key_type = EM_LONG_KEY;
                last_key_type = EM_LONG_KEY;
            }
        }
    }
    return key_type;
}

static void handle_key(hum_comps_t *this)
{
    key_type_t key_type;
    key_type = get_key(this);
    if (key_type == EM_NO_KEY)
    {
        return;
    }
    else if (key_type == EM_SHORT_KEY)
    {
        switch (this->down_key)
        {
        case MD_S_KEY:
            break;
        default:
            break;
        }

        switch (this->up_key)
        {
        case ~MD_S_KEY &MD_KEY_MASK:
            on_s_key();
            break;
        case ~MD_M_KEY &MD_KEY_MASK:
            on_m_key();
            break;
        case ~MD_J_KEY &MD_KEY_MASK:
            on_j_key();
            break;
        default:
            break;
        }
    }
    else if (key_type == EM_LONG_KEY)
    {
        switch (this->down_key)
        {
        case MD_S_KEY:
            on_long_s_key();
            break;
        case MD_M_KEY:
            on_long_m_key();
            break;
        case MD_J_KEY:
            on_long_j_key();
            break;
        case MD_S_KEY &MD_J_KEY:
            on_long_s_and_j_key();
            break;
        default:
            break;
        }
        switch (this->up_key)
        {
        case (~MD_S_KEY | ~MD_J_KEY) & MD_KEY_MASK:
            break;
        default:
            break;
        }
    }
}

uint8_t hum_comps_send_msg(mode_type_t enter_mode, uint8_t opt)
{
    switch (enter_mode)
    {
    case EM_NORMAL_MODE:
        enter_normal_mode(opt);
        break;
    case EM_REPORT_MODE:
        enter_report_mode();
        break;
    case EM_SELF_TEST_MODE:
        enter_self_test_mode();
        break;
    default:
        enter_default_mode(opt);
        break;
    }
    return 0;
}

static void handle_lcd_refresh(void)
{
    mode_comps[hum_comps.current_mode].display(mode_comps[hum_comps.current_mode].dis_option);
    if (hum_comps.current_mode != EM_SELF_TEST_MODE)
    {
        display_special();
    }
}

static void hum_comps_init(hum_comps_t *const this)
{
    clr_lcd();
}

static void hum_comps_task_handle(void)////Execution interval is 50 ms
{
    
    hum_comps_t *const this=hum_comps.this;
    if(this->do_init==1)
    {
        this->init(this);
        this->do_init=0;
    }
    if(!(this->count%6)&&(this->count<92))
    {
         lcd_test(this);//interval time 300ms
        
    }
    if(this->count==92)
    {
        handle_key(this);
        handle_lcd_refresh();
    }
    else
    {
        this->count++;
        if(this->count==92)
        {
            hum_comps.dis_oper_mark._bit.test_ok=1;
            enter_self_test_mode();
        }
    }
}

mode_comps_t  mode_comps[]=//Handling of keys in different modes
{	
    {"self_test_mode"    ,EM_SELF_TEST_MODE     ,nop                       ,nop                       ,nop          	         ,nop			                  ,nop               	          ,nop                            ,nop                            ,self_test_mode_display    ,0,0},
    {"normal mode"       ,EM_NORMAL_MODE        ,normal_mode_on_s_key      ,normal_mode_on_m_key      ,normal_mode_on_j_key      ,nop                             ,normal_mode_on_long_m_key      ,normal_mode_on_long_j_key      ,normal_mode_on_long_s_and_j_key,normal_mode_display       ,0,0},
    {"debug mode"        ,EM_DEBUG_MODE         ,debug_mode_on_s_key       ,debug_mode_on_m_key       ,debug_mode_on_j_key       ,nop                             ,debug_mode_on_long_m_key       ,debug_mode_on_long_j_key       ,debug_mode_on_long_s_and_j_key ,debug_mode_display        ,0,0},
    {"password mode"     ,EM_PWD_MODE           ,pwd_mode_on_s_key         ,pwd_mode_on_m_key         ,pwd_mode_on_j_key         ,nop		                      ,pwd_mode_on_long_m_key         ,nop                            ,pwd_mode_on_long_s_and_j_key   ,pwd_mode_display          ,0,0},
    {"param_query mode"  ,EM_PARAM_QUERY_MODE   ,param_query_mode_on_s_key ,param_query_mode_on_m_key ,nop                       ,nop		                      ,param_query_mode_on_long_m_key ,nop                            ,nop                            ,param_query_mode_display  ,0,0},
    {"param_modify mode" ,EM_PARAM_MODIFY_MODE  ,param_modify_mode_on_s_key,param_modify_mode_on_m_key,param_modify_mode_on_j_key,param_modify_mode_on_long_s_key ,nop                            ,nop                            ,nop                            ,param_modify_mode_display ,0,0},
    {"report_mode"       ,EM_REPORT_MODE        ,nop                       ,nop                       ,nop          	         ,nop			                  ,nop               	          ,nop                            ,nop                            ,report_mode_display       ,0,0},
};

hum_comps_t hum_comps=
{

    "",     //char *desc;
    &hum_comps,                    //struct _HUM_COMPONENTS *this;
    1,                             //int   do_init;//Whether to initialize,1:init 0,no init
    hum_comps_init,                //void (*const init)(struct _HUM_COMPONENTS *);
    0,                             //unsigned long count;            //task_handle Called counter
    
    ///******************************lcd seg define******************************/
    
    //0    1     2     3    4     5    6    7    8      9     A   b     C     d    E     F     H     G   h    c      J     L    n    N    o    P    q    r    t    U   _    -   NULL
    {0x5F,0x50, 0x3D, 0x79, 0x72,0x6B,0x6F,0x51, 0x7F, 0x7B,0x77,0x6E, 0x0F, 0x7C,0x2F, 0x27, 0x76,0x4F,0x66, 0x2C,0x58, 0x0E, 0x64,0x57,0x6C,0x37,0x73,0x24,0x2E,0x5E,0x08,0x20,0x00},
    8,//uint8_t dig0_0;
    8,//uint8_t dig0_1;
    0,//uint8_t dot0_pos;
    
    8,//uint8_t dig1_0;
    8,//uint8_t dig1_1;
    8,//uint8_t dig1_2;
    8,//uint8_t dig1_3;
    0,//uint8_t dot1_pos;
    
    8,//uint8_t dig2_0;
    8,//uint8_t dig2_1;
    8,//uint8_t dig2_2;
    8,//uint8_t dig2_3;
    8,//uint8_t dig2_4;
    8,//uint8_t dig2_5
    0,//uint8_t dot2_pos;

    8,//uint8_t dig3_0;
    8,//uint8_t dig3_1;
    8,//uint8_t dig3_2;
    8,//uint8_t dig3_3;
    8,//uint8_t dig3_4;
    8,//uint8_t dig3_5;
    8,//char          dot3_pos;

    {0},//union dis_oper_mark;
    0,//int cursor_0;//0 line cursor position
    0,//int cursor_1;
    0,//int cursor_2;
    0,//int cursor_3;
    0,//int cursor_0_count;
    0,//int cursor_1_count;
    0,//int cursor_2_count;
    0,//int cursor_3_count;
    /*******************end lcd seg define **************************/ 
    
    EM_SELF_TEST_MODE,//mode_type_t   current_mode;
    0,//int16_t up_key;
    MD_KEY_MASK,//int16_t down_key;
    hum_comps_send_msg,//uint8_t (*const send_msg)(mode_type_t enter_mode,uint8_t opt);
    get_key,//int  (*const get_key)(struct _HUM_COMPONENTS *);
    hum_comps_task_handle,//void (*const task_handle)(void);
    
    
    //TODO
    
};