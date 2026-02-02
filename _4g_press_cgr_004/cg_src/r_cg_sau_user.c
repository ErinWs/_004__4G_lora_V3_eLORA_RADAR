/***********************************************************************************************************************
 * DISCLAIMER
 * This software is supplied by Renesas Electronics Corporation and is only intended for use with Renesas products.
 * No other uses are authorized. This software is owned by Renesas Electronics Corporation and is protected under all
 * applicable laws, including copyright laws.
 * THIS SOFTWARE IS PROVIDED "AS IS" AND RENESAS MAKES NO WARRANTIESREGARDING THIS SOFTWARE, WHETHER EXPRESS, IMPLIED
 * OR STATUTORY, INCLUDING BUT NOT LIMITED TO WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NON-INFRINGEMENT.  ALL SUCH WARRANTIES ARE EXPRESSLY DISCLAIMED.TO THE MAXIMUM EXTENT PERMITTED NOT PROHIBITED BY
 * LAW, NEITHER RENESAS ELECTRONICS CORPORATION NOR ANY OF ITS AFFILIATED COMPANIES SHALL BE LIABLE FOR ANY DIRECT,
 * INDIRECT, SPECIAL, INCIDENTAL OR CONSEQUENTIAL DAMAGES FOR ANY REASON RELATED TO THIS SOFTWARE, EVEN IF RENESAS OR
 * ITS AFFILIATES HAVE BEEN ADVISED OF THE POSSIBILITY OF SUCH DAMAGES.
 * Renesas reserves the right, without notice, to make changes to this software and to discontinue the availability
 * of this software. By using this software, you agree to the additional terms and conditions found by accessing the
 * following link:
 * http://www.renesas.com/disclaimer
 *
 * Copyright (C) 2016 Renesas Electronics Corporation. All rights reserved.
 ***********************************************************************************************************************/

/***********************************************************************************************************************
 * File Name    : r_cg_sau_user.c
 * Version      : Applilet4 for R7F0C003/004 V1.00.00.01 [01 Mar 2016]
 * Device(s)    : R7F0C004M
 * Tool-Chain   : CCRL
 * Description  : This file implements device driver for SAU module.
 * Creation Date: 2021/6/18 星期五
 ***********************************************************************************************************************/

/***********************************************************************************************************************
Includes
***********************************************************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_sau.h"
/* Start user code for include. Do not edit comment generated here */
#include "base_types.h"
#include "sci_master.h"
#include "serial_forwarder.h"
#include "r_cg_rtc.h"
#include "device.h"
#include "r_cg_tau.h"
#include "hum.h"
#include "irc.h"
#include "net.h"
#include "modbus.h"
#include "elora.h"
#include "serial_forwarder.h"
/* End user code. Do not edit comment generated here */
#include "r_cg_userdefine.h"

/***********************************************************************************************************************
Pragma directive
***********************************************************************************************************************/
#pragma interrupt r_uart0_interrupt_send(vect = INTST0)
#pragma interrupt r_uart0_interrupt_receive(vect = INTSR0)
#pragma interrupt r_uart1_interrupt_send(vect = INTST1)
#pragma interrupt r_uart1_interrupt_receive(vect = INTSR1)
#pragma interrupt r_uart2_interrupt_send(vect = INTST2)
#pragma interrupt r_uart2_interrupt_receive(vect = INTSR2)
#pragma interrupt r_uart3_interrupt_send(vect = INTST3)
#pragma interrupt r_uart3_interrupt_receive(vect = INTSR3)
/* Start user code for pragma. Do not edit comment generated here */
/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
Global variables and functions
***********************************************************************************************************************/
extern volatile uint8_t *gp_uart0_tx_address; /* uart0 send buffer address */
extern volatile uint16_t g_uart0_tx_count;    /* uart0 send data number */
extern volatile uint8_t *gp_uart0_rx_address; /* uart0 receive buffer address */
extern volatile uint16_t g_uart0_rx_count;    /* uart0 receive data number */
extern volatile uint16_t g_uart0_rx_length;   /* uart0 receive data length */
extern volatile uint8_t *gp_uart1_tx_address; /* uart1 send buffer address */
extern volatile uint16_t g_uart1_tx_count;    /* uart1 send data number */
extern volatile uint8_t *gp_uart1_rx_address; /* uart1 receive buffer address */
extern volatile uint16_t g_uart1_rx_count;    /* uart1 receive data number */
extern volatile uint16_t g_uart1_rx_length;   /* uart1 receive data length */
extern volatile uint8_t *gp_uart2_tx_address; /* uart2 send buffer address */
extern volatile uint16_t g_uart2_tx_count;    /* uart2 send data number */
extern volatile uint8_t *gp_uart2_rx_address; /* uart2 receive buffer address */
extern volatile uint16_t g_uart2_rx_count;    /* uart2 receive data number */
extern volatile uint16_t g_uart2_rx_length;   /* uart2 receive data length */
extern volatile uint8_t *gp_uart3_tx_address; /* uart3 send buffer address */
extern volatile uint16_t g_uart3_tx_count;    /* uart3 send data number */
extern volatile uint8_t *gp_uart3_rx_address; /* uart3 receive buffer address */
extern volatile uint16_t g_uart3_rx_count;    /* uart3 receive data number */
extern volatile uint16_t g_uart3_rx_length;   /* uart3 receive data length */
/* Start user code for global. Do not edit comment generated here */
unsigned char uart0_rx_data;
unsigned char uart1_rx_data;
unsigned char uart2_rx_data;
unsigned char uart3_rx_data;

uint8_t uart0_is_running = 0;
uint8_t uart1_is_running = 0;
uint8_t uart2_is_running = 0;
uint8_t uart3_is_running = 0;

/* End user code. Do not edit comment generated here */

/***********************************************************************************************************************
 * Function Name: r_uart0_interrupt_receive
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart0_interrupt_receive(void)
{
    uint8_t rx_data;
    uint8_t err_type;

    err_type = (uint8_t)(SSR01 & 0x0007U);
    SIR01 = (uint16_t)err_type;

    if (err_type != 0U)
    {
        r_uart0_callback_error(err_type);
    }

    rx_data = RXD0;

    if (g_uart0_rx_length > g_uart0_rx_count)
    {
        *gp_uart0_rx_address = rx_data;
        gp_uart0_rx_address++;
        g_uart0_rx_count++;

        if (g_uart0_rx_length == g_uart0_rx_count)
        {
            r_uart0_callback_receiveend();
        }
    }
    else
    {
        r_uart0_callback_softwareoverrun(rx_data);
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart0_interrupt_send
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart0_interrupt_send(void)
{
    if (g_uart0_tx_count > 0U)
    {
        TXD0 = *gp_uart0_tx_address;
        gp_uart0_tx_address++;
        g_uart0_tx_count--;
    }
    else
    {
        r_uart0_callback_sendend();
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart0_callback_receiveend
 * Description  : This function is a callback function when UART0 finishes reception.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart0_callback_receiveend(void)
{
    /* Start user code. Do not edit comment generated here */

    // ircComps.recv_base_pt[*ircComps.recv_pos_pt] = uart0_rx_data;
    // *ircComps.recv_pos_pt += 1;
    // *ircComps.recv_pos_pt &= 0x7f;

    /*  modbusComps.recv_base_pt[*modbusComps.recv_pos_pt]=uart0_rx_data;
      *modbusComps.recv_pos_pt+=1;
      *modbusComps.recv_pos_pt&=0x3f;

      
       modbusComps.recv_cfg_base_pt[*modbusComps.recv_cfg_pos_pt]=uart0_rx_data;
      *modbusComps.recv_cfg_pos_pt+=1;
      *modbusComps.recv_cfg_pos_pt&=0x3f;
      */
   #if (MD_EXT_SCI_PERIPH_TYPE==MD_RADAR)
    if(hum_comps.current_mode==EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option !=0)
    {
        sf_comps.uart0_rx_enqueue_callback(uart0_rx_data);
    }
   #endif
   
    R_UART0_Receive(&uart0_rx_data, 1);
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart0_callback_softwareoverrun
 * Description  : This function is a callback function when UART0 receives an overflow data.
 * Arguments    : rx_data -
 *                    receive data
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart0_callback_softwareoverrun(uint16_t rx_data)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart0_callback_sendend
 * Description  : This function is a callback function when UART0 finishes transmission.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart0_callback_sendend(void)
{
/* Start user code. Do not edit comment generated here */
// #ifndef MD_MODBUS
//     ircComps.sendend_callback();
// #else
//     /*   if(modbusComps.sw._bit.baud_modified)
//        {
//           modbus_modify_baud(modbusComps.param_pt->baud,0);
//           modbusComps.sw._bit.baud_modified=0;
//        }
//        disable_modbus_send();
//        enable_modbus_receive();*/
// #endif

    // if (lora_comps.sw._bit.is_update_lora_param_to_module)
    // {
    //     WDTE = 'R';
    // }
   #if (MD_EXT_SCI_PERIPH_TYPE==MD_RADAR)
    if(hum_comps.current_mode==EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option !=0)
    {
         sf_comps.uart0_tx_complete_callback();
    }
   #endif
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart0_callback_error
 * Description  : This function is a callback function when UART0 reception error occurs.
 * Arguments    : err_type -
 *                    error type value
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart0_callback_error(uint8_t err_type)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart1_interrupt_receive
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart1_interrupt_receive(void)
{
    uint8_t rx_data;
    uint8_t err_type;

    err_type = (uint8_t)(SSR03 & 0x0007U);
    SIR03 = (uint16_t)err_type;

    if (err_type != 0U)
    {
        r_uart1_callback_error(err_type);
    }

    rx_data = RXD1;

    if (g_uart1_rx_length > g_uart1_rx_count)
    {
        *gp_uart1_rx_address = rx_data;
        gp_uart1_rx_address++;
        g_uart1_rx_count++;

        if (g_uart1_rx_length == g_uart1_rx_count)
        {
            r_uart1_callback_receiveend();
        }
    }
    else
    {
        r_uart1_callback_softwareoverrun(rx_data);
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart1_interrupt_send
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart1_interrupt_send(void)
{
    if (g_uart1_tx_count > 0U)
    {
        TXD1 = *gp_uart1_tx_address;
        gp_uart1_tx_address++;
        g_uart1_tx_count--;
    }
    else
    {
        r_uart1_callback_sendend();
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart1_callback_receiveend
 * Description  : This function is a callback function when UART1 finishes reception.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart1_callback_receiveend(void)
{
    /* Start user code. Do not edit comment generated here */
    R_UART1_Receive(&uart1_rx_data, 1);
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart1_callback_softwareoverrun
 * Description  : This function is a callback function when UART1 receives an overflow data.
 * Arguments    : rx_data -
 *                    receive data
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart1_callback_softwareoverrun(uint16_t rx_data)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart1_callback_sendend
 * Description  : This function is a callback function when UART1 finishes transmission.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart1_callback_sendend(void)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart1_callback_error
 * Description  : This function is a callback function when UART1 reception error occurs.
 * Arguments    : err_type -
 *                    error type value
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart1_callback_error(uint8_t err_type)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart2_interrupt_receive
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart2_interrupt_receive(void)
{
    uint8_t rx_data;
    uint8_t err_type;

    err_type = (uint8_t)(SSR11 & 0x0007U);
    SIR11 = (uint16_t)err_type;

    if (err_type != 0U)
    {
        r_uart2_callback_error(err_type);
    }

    rx_data = RXD2;

    if (g_uart2_rx_length > g_uart2_rx_count)
    {
        *gp_uart2_rx_address = rx_data;
        gp_uart2_rx_address++;
        g_uart2_rx_count++;

        if (g_uart2_rx_length == g_uart2_rx_count)
        {
            r_uart2_callback_receiveend();
        }
    }
    else
    {
        r_uart2_callback_softwareoverrun(rx_data);
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart2_interrupt_send
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart2_interrupt_send(void)
{
    if (g_uart2_tx_count > 0U)
    {
        TXD2 = *gp_uart2_tx_address;
        gp_uart2_tx_address++;
        g_uart2_tx_count--;
    }
    else
    {
        r_uart2_callback_sendend();
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart2_callback_receiveend
 * Description  : This function is a callback function when UART2 finishes reception.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart2_callback_receiveend(void)
{
    /* Start user code. Do not edit comment generated here */
    // if(rx_data!='\0')

#if (MD_PRODUCT_NAME == MD_4G)
    {
        netComps.store_buffer(uart2_rx_data);
    }
#elif (MD_PRODUCT_NAME == MD_LORA)
    lora_comps.recv_1byte_callback(uart2_rx_data);
#endif
    
    R_UART2_Receive(&uart2_rx_data, 1);

    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart2_callback_softwareoverrun
 * Description  : This function is a callback function when UART2 receives an overflow data.
 * Arguments    : rx_data -
 *                    receive data
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart2_callback_softwareoverrun(uint16_t rx_data)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart2_callback_sendend
 * Description  : This function is a callback function when UART2 finishes transmission.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart2_callback_sendend(void)
{
/* Start user code. Do not edit comment generated here */
#if (MD_PRODUCT_NAME == MD_LORA)
    {
        lora_comps.sendend_callback();
    }
#endif

    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart2_callback_error
 * Description  : This function is a callback function when UART2 reception error occurs.
 * Arguments    : err_type -
 *                    error type value
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart2_callback_error(uint8_t err_type)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart3_interrupt_receive
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart3_interrupt_receive(void)
{
    uint8_t rx_data;
    uint8_t err_type;

    err_type = (uint8_t)(SSR13 & 0x0007U);
    SIR13 = (uint16_t)err_type;

    if (err_type != 0U)
    {
        r_uart3_callback_error(err_type);
    }

    rx_data = RXD3;

    if (g_uart3_rx_length > g_uart3_rx_count)
    {
        *gp_uart3_rx_address = rx_data;
        gp_uart3_rx_address++;
        g_uart3_rx_count++;

        if (g_uart3_rx_length == g_uart3_rx_count)
        {
            r_uart3_callback_receiveend();
        }
    }
    else
    {
        r_uart3_callback_softwareoverrun(rx_data);
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart3_interrupt_send
 * Description  : None
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void __near r_uart3_interrupt_send(void)
{
    if (g_uart3_tx_count > 0U)
    {
        TXD3 = *gp_uart3_tx_address;
        gp_uart3_tx_address++;
        g_uart3_tx_count--;
    }
    else
    {
        r_uart3_callback_sendend();
    }
}
/***********************************************************************************************************************
 * Function Name: r_uart3_callback_receiveend
 * Description  : This function is a callback function when UART3 finishes reception.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart3_callback_receiveend(void)
{
    /* Start user code. Do not edit comment generated here */
    #if (MD_EXT_SCI_PERIPH_TYPE==MD_RADAR)
    {
        if(hum_comps.current_mode==EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option !=0)
        {
            sf_comps.uart3_rx_enqueue_callback(uart3_rx_data);
        }
    }
    #endif
    sci_comps.recv_1byte_callback(uart3_rx_data);
    R_UART3_Receive(&uart3_rx_data, 1);
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart3_callback_softwareoverrun
 * Description  : This function is a callback function when UART3 receives an overflow data.
 * Arguments    : rx_data -
 *                    receive data
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart3_callback_softwareoverrun(uint16_t rx_data)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart3_callback_sendend
 * Description  : This function is a callback function when UART3 finishes transmission.
 * Arguments    : None
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart3_callback_sendend(void)
{
    /* Start user code. Do not edit comment generated here */
    sci_comps.sendend_callback();
    #if (MD_EXT_SCI_PERIPH_TYPE==MD_RADAR)
    {
        if(hum_comps.current_mode==EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option !=0)
        {
             sf_comps.uart3_tx_complete_callback();
        }
    }
    #endif
    /* End user code. Do not edit comment generated here */
}
/***********************************************************************************************************************
 * Function Name: r_uart3_callback_error
 * Description  : This function is a callback function when UART3 reception error occurs.
 * Arguments    : err_type -
 *                    error type value
 * Return Value : None
 ***********************************************************************************************************************/
static void r_uart3_callback_error(uint8_t err_type)
{
    /* Start user code. Do not edit comment generated here */
    /* End user code. Do not edit comment generated here */
}

/* Start user code for adding. Do not edit comment generated here */
void disable_uart0(void)
{
    R_UART0_Stop();
    uart0_is_running = 0;
}
void enable_uart0(void)
{
    R_UART0_Receive(&uart0_rx_data, 1);
    R_UART0_Start();
    uart0_is_running = 1;
}

void disable_uart1(void)
{
    R_UART1_Stop();
    uart1_is_running = 0;
}
void enable_uart1(void)
{
    R_UART1_Receive(&uart1_rx_data, 1);
    R_UART1_Start();
    uart1_is_running = 1;
}

void enable_uart2(void)
{
    R_UART2_Receive(&uart2_rx_data, 1);
    R_UART2_Start();
    uart2_is_running = 1;
}
void disable_uart2(void)
{
    R_UART2_Stop();
    uart2_is_running = 0;
}

void enable_uart3(void)
{
    R_UART3_Receive(&uart3_rx_data, 1);
    R_UART3_Start();
    uart3_is_running = 1;
}

void disable_uart3(void)
{
    R_UART3_Stop();
    uart3_is_running = 0;
}

void config_uart3(uint32_t baud, int16_t parity)
{
    // unsigned int pari = parity % 5;
    // pari <<= 8;

    // R_UART3_Stop();

    // if (baud == 0) // 1200
    // {
    //     SDR12 = SDR13 = (((long)250000 * 512) / (1200 * 2) - 512) & 0xfe00;
    // }
    // if (baud == 1) // 2400
    // {
    //     SDR12 = SDR13 = (((long)250000 * 512) / (2400 * 2) - 512) & 0xfe00;
    // }
    // else if (baud == 2) // 4800
    // {
    //     SDR12 = SDR13 = (((long)250000 * 512) / (4800 * 2) - 512) & 0xfe00;
    // }
    // else if (baud == 3) // 9600
    // {
    //     SDR12 = SDR13 = (((long)250000 * 512) / (9600 * 2) - 512) & 0xfe00;
    // }
    // else if (baud == 4) // 19200
    // {
    //     SDR12 = SDR13 = (((long)250000 * 512) / ((long)19200 * 2) - 512) & 0xfe00;
    // }
    // SCR12 = _8000_SAU_TRANSMISSION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB |
    //         _0010_SAU_STOP_1 | _0007_SAU_LENGTH_8;
    // SCR13 = _4000_SAU_RECEPTION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB | _0010_SAU_STOP_1 |
    //         _0007_SAU_LENGTH_8;

     /* Set RxD3 pin */
    PFSEG3 &= 0xFEU;
    PM3 |= 0x10U;
    /* Set TxD3 pin */
    PFSEG3 &= 0xFDU;
    PM3 &= 0xDFU;
    P3 |= 0x20U;
}

void deconfig_uart3(void)
{
    PFSEG3 &= 0xFEU;
    PM3 |= 0x10U;
    /* Set TxD3 pin */
    PFSEG3 &= 0xFDU;
    PM3 |=  0x20U;
   // P3 |= 0x20U;
}


void disable_uart0_send(void)
{
    STMK0 = 1U; /* disable INTST0 interrupt */
    ST0 |= _0001_SAU_CH0_STOP_TRG_ON;
    SOE0 &= ~_0001_SAU_CH0_OUTPUT_ENABLE; /* disable UART0 output */
    STIF0 = 0U;
    SO0 |= _0001_SAU_CH0_DATA_OUTPUT_1; /* output level normal */
}

void enable_uart0_send(void)
{
    SO0 |= _0001_SAU_CH0_DATA_OUTPUT_1;  /* output level normal */
    SOE0 |= _0001_SAU_CH0_OUTPUT_ENABLE; /* enable UART0 output */
    SS0 |= _0001_SAU_CH0_START_TRG_ON;   /* enable UART0 receive and transmit */
    STIF0 = 0U;                          /* clear INTST0 interrupt flag */
    STMK0 = 0U;                          /* enable INTST0 interrupt */
}

void disable_uart0_receive(void)
{
    SRMK0 = 1U;                       /* disable INTSR0 interrupt */
    ST0 |= _0002_SAU_CH1_STOP_TRG_ON; /* disable UART0 receive and transmit */
    SRIF0 = 0U;                       /* clear INTSR0 interrupt flag */
}

void enable_uart0_receive(void)
{
    R_UART0_Receive(&uart0_rx_data, 1);
    SS0 |= _0002_SAU_CH1_START_TRG_ON; /* enable UART0 receive and transmit */
    SRIF0 = 0U;                        /* clear INTSR0 interrupt flag */
    SRMK0 = 0U;                        /* enable INTSR0 interrupt */
}



 void modify_uart0_baud(int baud, int parity)
{
    unsigned int pari = parity % 4;
    R_UART0_Stop();

    pari <<= 8;
    if (baud == 0) // 1200
    {
        SDR00 = SDR01 = (((long)250000 * 512) / (1200 * 2) - 512) & 0xfe00;
        // SPS0 = _0005_SAU_CK00_FCLK_5 | _0050_SAU_CK01_FCLK_5;
    }
    if (baud == 1) // 2400
    {
        SDR00 = SDR01 = (((long)250000 * 512) / (2400 * 2) - 512) & 0xfe00;
        // SPS0 = _0004_SAU_CK00_FCLK_4 | _0040_SAU_CK01_FCLK_4;
    }
    else if (baud == 2) // 4800
    {
        SDR00 = SDR01 = (((long)250000 * 512) / (4800 * 2) - 512) & 0xfe00;
        // SPS0 = _0003_SAU_CK00_FCLK_3 | _0030_SAU_CK01_FCLK_3;
    }
    else if (baud == 3) // 9600
    {
        SDR00 = SDR01 = (((long)250000 * 512) / (9600 * 2) - 512) & 0xfe00;
        // SPS0 = _0002_SAU_CK00_FCLK_2 | _0020_SAU_CK01_FCLK_2;
    }
    else if (baud == 4) // 19200
    {
        SDR00 = SDR01 = (((long)250000 * 512) / ((long)19200 * 2) - 512) & 0xfe00;
        // SPS0 = _0001_SAU_CK00_FCLK_1 | _0010_SAU_CK01_FCLK_1;
    }
    SCR00 = _8000_SAU_TRANSMISSION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB |
            _0010_SAU_STOP_1 | _0007_SAU_LENGTH_8;
    SCR01 = _4000_SAU_RECEPTION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB | _0010_SAU_STOP_1 |
            _0007_SAU_LENGTH_8;
}

void modify_uart2_baud(int baud, int parity)
{

    unsigned int pari = parity % 5;
    int is_sau1_ch_2_3_running = 0;
    unsigned int SPS1_C;
    if (baud < 0 || baud > 4)
    {
        return;
    }
    SPS1_C = SPS1;
    SPS1_C &= 0x00f0;

    if (SE1 >> 2 & 1 || SE1 >> 3 & 1)
    {
        is_sau1_ch_2_3_running = 1;
       // R_UART3_Stop();
    }
    R_UART2_Stop();

    pari <<= 8;
    if (baud == 0) // 1200
    {
        // SDR00=SDR01 =(((long)250000*512)/(1200*2)-512)&0xfe00;
        SPS1 = _0005_SAU_CK00_FCLK_5 | SPS1_C;
    }
    if (baud == 1) // 2400
    {
        // SDR00=SDR01 =(((long)250000*512)/(2400*2)-512)&0xfe00;
        SPS1 = _0004_SAU_CK00_FCLK_4 | SPS1_C;
    }
    else if (baud == 2) // 4800
    {
        // SDR00=SDR01 =(((long)250000*512)/(4800*2)-512)&0xfe00;
        SPS1 = _0003_SAU_CK00_FCLK_3 | SPS1_C;
    }
    else if (baud == 3) // 9600
    {
        //  SDR00=SDR01 =(((long)250000*512)/(9600*2)-512)&0xfe00;
        SPS1 = _0002_SAU_CK00_FCLK_2 | SPS1_C;
    }
    else if (baud == 4) // 19200
    {
        // SDR00=SDR01 =(((long)250000*512)/((long)19200*2)-512)&0xfe00;
        SPS1 = _0001_SAU_CK00_FCLK_1 | SPS1_C;
    }

    SCR10 = _8000_SAU_TRANSMISSION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB |
            _0010_SAU_STOP_1 | _0007_SAU_LENGTH_8;
    SDR10 = 0xce00; // _4400_UART2_TRANSMIT_DIVISOR;

    SCR11 = _4000_SAU_RECEPTION | _0000_SAU_INTSRE_MASK | pari | _0080_SAU_LSB | _0010_SAU_STOP_1 |
            _0007_SAU_LENGTH_8;
    SDR11 = 0xce00; //_4400_UART2_RECEIVE_DIVISOR;

    // if (is_sau1_ch_2_3_running)
    // {
    //     R_UART3_Start();
    // }
}



// int modbus_modify_baud(int baud, int parity)
// {
//     if (baud == 0 || baud > 4)
//     {
//         return 1;
//     }

//     modify_uart0_baud(baud, parity);
//     return 0;
// }




/* End user code. Do not edit comment generated here */
