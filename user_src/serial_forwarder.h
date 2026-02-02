#ifndef SERIAL_FORWARDER_H
#define SERIAL_FORWARDER_H

typedef struct
{
    volatile uint32_t rx0_bytes;
    volatile uint32_t rx3_bytes;
    volatile uint32_t tx0_bytes;
    volatile uint32_t tx3_bytes;
    volatile uint32_t rx0_overflow;
    volatile uint32_t rx3_overflow;
} sf_stats_t;

typedef struct sf_comps_t
{
    uint8_t is_initialized;
    sf_stats_t stats;
    volatile uint8_t forwarder_enable;
    void (*const uart0_rx_enqueue_callback)(uint8_t data);
    void (*const uart3_rx_enqueue_callback)(uint8_t data);
    void (*const uart0_tx_complete_callback)(void);
    void (*const uart3_tx_complete_callback)(void);
    void (*const task_handler)(void);
} sf_comps_t;
extern sf_comps_t sf_comps;
#endif