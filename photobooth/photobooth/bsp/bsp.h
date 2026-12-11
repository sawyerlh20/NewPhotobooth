// bsp.h
// Board support: everything that is about the LaunchPad itself
// (clock, delays, LED, buttons, debug UART, shared uDMA setup).
//
// Drivers build on top of this layer. bsp_delay_ms(), bsp_delay_us() and
// bsp_udma_init() are called by the provided drivers, so keep their names
// and signatures.
//
// Call init_system() first in main: it sets the 80 MHz system clock, the
// LED, the two buttons and the debug UART (UARTprintf() from utils/uartstdio).
#ifndef BSP_H
#define BSP_H

#include <stdint.h>
#include <stdbool.h>

// The two on-board buttons.
typedef enum
{
    BSP_BUTTON_SW1,
    BSP_BUTTON_SW2
} bsp_button_t;

// Set the system clock and set up the LED, buttons and debug UART. Call first in main.
void init_system(void);

// Turn the red LED on.
void bsp_led_on(uint8_t led_pin);

// Turn the red LED off.
void bsp_led_off(uint8_t led_pin);

// True while the button is held down (no debouncing).
bool bsp_button_read(bsp_button_t button);

// True once per press, after debouncing.
bool bsp_button_was_pressed(bsp_button_t button);

// Busy-wait for the given number of milliseconds.
void bsp_delay_ms(uint32_t ms);

// Busy-wait for the given number of microseconds.
void bsp_delay_us(uint32_t us);

// Enable the uDMA controller and give it its channel control table.
// Safe to call more than once; every driver that uses DMA calls it from its
// own init, and the table is shared (drivers must use different channels).
void bsp_udma_init(void);

void escalateLEDS(void);

#endif // BSP_H
