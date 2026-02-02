#include "r_cg_macrodriver.h"
#include "base_types.h"
#include "r_cg_sau.h"
#include "hum.h"
#include "sci_master.h"
#include "serial_forwarder.h"

#include "string.h"
#include "math.h"
#include "stdio.h"
#include "stdlib.h"

#define SF_RINGBUF_SIZE 32U
#define SF_ENTER_CRITICAL()  do { DI(); } while(0)
#define SF_EXIT_CRITICAL()   do { EI(); } while(0)
#define MD_IRC_RS485_VCM_ON  P1_bit.no5=1
#define MD_IRC_RS485_VCM_OFF P1_bit.no5=0

static void uart0_write_byte(uint8_t b)
{
    R_UART0_Send(&b, 1);
}

static void uart3_write_byte(uint8_t b)
{
    R_UART3_Send(&b, 1);
}

static void enable_uart0_com(void)
{
    enable_uart0();
}
static void disable_uart0_com(void)
{
    disable_uart0();
}
static uint32_t config_uart0_com(uint32_t baud, int16_t parity)
{
    if (baud == 9600)
    {
        modify_uart0_baud(3, parity);
    }
    else if (baud == 2400)
    {
        modify_uart0_baud(1, parity);
    }
    return baud;
}

static void enable_uart3_com(void)
{
    enable_uart3();
}
static void disable_uart3_com(void)
{
    disable_uart3();
}

static void config_uart3_com(uint32_t baud, int16_t parity)
{
    config_uart3(baud, parity);
}

static void deconfig_uart3_com(void)
{
    deconfig_uart3();
}
/////portable end/////

typedef struct ringbuf_t{
    uint8_t *buffer;
    uint16_t mask;             /* size - 1 */
    volatile uint16_t head;    /* consumer updates (read index) */
    volatile uint16_t tail;    /* producer updates (write index) */
} ringbuf_t;

static struct sf_misc_t
{
    ringbuf_t rb0to3;
    ringbuf_t rb3to0;
    uint8_t rb0to3_storage[SF_RINGBUF_SIZE];
    uint8_t rb3to0_storage[SF_RINGBUF_SIZE];
    boolean_t uart3_tx_active;
    boolean_t uart0_tx_active;
}sf_misc;

static void ringbuf_init(ringbuf_t *rb, uint8_t *buf, uint16_t size_pow2)
{
    rb->buffer = buf;
    rb->mask = (uint16_t)(size_pow2 - 1U);
    rb->head = 0;
    rb->tail = 0;
}

static uint16_t ringbuf_count(const ringbuf_t *rb)
{
    return (uint16_t)(rb->tail - rb->head) & rb->mask;
}

static uint16_t ringbuf_space(const ringbuf_t *rb)
{
    return (uint16_t)(rb->mask - ringbuf_count(rb));
}

static boolean_t ringbuf_push_byte(ringbuf_t *rb, uint8_t b)
{
    uint16_t tail = rb->tail;
    uint16_t next = (uint16_t)((tail + 1U) & rb->mask);
    if (next == rb->head) {
        return FALSE;
    }
    rb->buffer[tail] = b;
    rb->tail = next;
    return TRUE;
}


static boolean_t ringbuf_pop(ringbuf_t *rb, uint8_t *b)
{
    uint16_t head = rb->head;
    if (head == rb->tail) {
        return FALSE; 
    }
    *b = rb->buffer[head];
    rb->head = (uint16_t)((head + 1U) & rb->mask);
    return TRUE;
}

static uint16_t ringbuf_pop_bulk(ringbuf_t *rb, uint8_t *dst, uint16_t maxlen)
{
    uint16_t head = rb->head;
    uint16_t tail = rb->tail;
    uint16_t linear;
    uint16_t tocopy;
    if (head == tail) return 0;
    linear = (tail > head) ? (tail - head) : ((rb->mask + 1U) - head);
    tocopy = (linear > maxlen) ? maxlen : linear;
    memcpy(dst, &rb->buffer[head], tocopy);
    rb->head = (uint16_t)((head + tocopy) & rb->mask);
    return tocopy;
}

void sf_serial_forwarder_init(void)
{
    memset(&sf_comps.stats, 0, sizeof(sf_comps.stats));
    ringbuf_init(&sf_misc.rb0to3, sf_misc.rb0to3_storage, (uint16_t)SF_RINGBUF_SIZE);
    ringbuf_init(&sf_misc.rb3to0, sf_misc.rb3to0_storage, (uint16_t)SF_RINGBUF_SIZE);
    sf_misc.uart3_tx_active = FALSE;
    sf_misc.uart0_tx_active = FALSE;
    sf_comps.is_initialized = 1;
 }


void sf_uart0_rx_enqueue_callback(uint8_t data)
{
    if (!ringbuf_push_byte(&sf_misc.rb0to3, data)) 
    {
        sf_comps.stats.rx0_overflow++;
    }
    else
    {
        sf_comps.stats.rx0_bytes++;
    }
}

void sf_uart3_rx_enqueue_callback(uint8_t data)
{
    if (!ringbuf_push_byte(&sf_misc.rb3to0, data)) 
    {
        sf_comps.stats.rx3_overflow++;
    } 
    else 
    {
        sf_comps.stats.rx3_bytes++;
    }
}

static void sf_start_send_to_uart3_from_buffer(void)
{
    uint8_t b;
    boolean_t has;
    SF_ENTER_CRITICAL();
    has = ringbuf_pop(&sf_misc.rb0to3, &b);
    SF_EXIT_CRITICAL();
    if (has)
    {
         uart3_write_byte(b);
        sf_misc.uart3_tx_active = TRUE;
        sf_comps.stats.tx3_bytes++;
    }
}


static void sf_start_send_to_uart0_from_buffer(void)
{
    uint8_t b;
    boolean_t has;
    SF_ENTER_CRITICAL();
    has = ringbuf_pop(&sf_misc.rb3to0, &b);
    SF_EXIT_CRITICAL();
    if (has) 
    {
        uart0_write_byte(b);
        sf_misc.uart0_tx_active = TRUE;
        sf_comps.stats.tx0_bytes++;
    }
}


void sf_uart0_tx_complete_handler(void)
{
    uint8_t b;
    boolean_t has;
    SF_ENTER_CRITICAL();
    has = ringbuf_pop(&sf_misc.rb3to0, &b);
    SF_EXIT_CRITICAL();
    if (has) 
    {
        uart0_write_byte(b);
        sf_comps.stats.tx0_bytes++;
    }
    else
    {
        sf_misc.uart0_tx_active = FALSE;
    }
}


void sf_uart3_tx_complete_handler(void)
{
    uint8_t b;
    boolean_t has;
    SF_ENTER_CRITICAL();
    has = ringbuf_pop(&sf_misc.rb0to3, &b);
    SF_EXIT_CRITICAL();
    if (has)
    {
        uart3_write_byte(b);
        sf_comps.stats.tx3_bytes++;
    }
    else
    {
       sf_misc.uart3_tx_active = FALSE;
    }
}

void sf_serial_forwarder_poll_task(void)
{
    #if (MD_EXT_SCI_PERIPH_TYPE==MD_RADAR)
    {
        if(hum_comps.current_mode==EM_DEBUG_MODE && mode_comps[hum_comps.current_mode].dis_option !=0)
        {
            if(!sf_comps.forwarder_enable)
            {
                sf_comps.forwarder_enable = 1;
                sf_comps.is_initialized = 0;
                sci_comps.send_msg(SCI_FSM_IDLE, 0, 1); //disable sci fsm state polling
                MD_SCI_MASTER_PERIPH_VCM_ON;
                MD_IRC_RS485_VCM_ON;
                config_uart0_com(9600,0);
                enable_uart0_com();
                config_uart3_com(9600,0);
                enable_uart3_com(); 
            }
        }
        else
        {
            if(sf_comps.forwarder_enable)
            {
                sf_comps.forwarder_enable = 0;
                sci_comps.send_msg(SCI_FSM_IDLE, 0, 0); //enable sci fsm state polling
                MD_SCI_MASTER_PERIPH_VCM_OFF;
                MD_IRC_RS485_VCM_OFF;
                disable_uart0_com();
                disable_uart3_com();
                deconfig_uart3_com();
            }
        }
        if(sf_comps.forwarder_enable)
        {
            if(!sf_comps.is_initialized)
            {
                sf_serial_forwarder_init();
                return;
            }
            if (!sf_misc.uart3_tx_active && ringbuf_count(&sf_misc.rb0to3) > 0) 
            {
                sf_start_send_to_uart3_from_buffer();
            }
            if (!sf_misc.uart0_tx_active && ringbuf_count(&sf_misc.rb3to0) > 0) 
            {
                sf_start_send_to_uart0_from_buffer();
            }
        }
    }
    #endif
}

sf_comps_t sf_comps =
{
    0,// .is_initialized = FALSE,
    {0},// .stats = {0},
    0,// .forwarder_enable = 0,
    sf_uart0_rx_enqueue_callback,// .uart0_rx_enqueue_callback = sf_uart0_rx_enqueue_callback,
    sf_uart3_rx_enqueue_callback,// .uart3_rx_enqueue_callback = sf_uart3_rx_enqueue_callback,
    sf_uart0_tx_complete_handler,// .uart0_tx_complete_handler = sf_uart0_tx_complete_handler,
    sf_uart3_tx_complete_handler,// .uart3_tx_complete_handler = sf_uart3_tx_complete_handler,
    sf_serial_forwarder_poll_task// .task_handler = sf_serial_forwarder_poll_task,
};