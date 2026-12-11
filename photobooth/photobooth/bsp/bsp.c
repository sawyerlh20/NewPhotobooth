/**
 * @file    bsp.c
 * @brief   Board support implementation for the EK-TM4C123GXL.
 */

// System clock: 16 MHz crystal -> PLL (400 MHz) / 2 / 2.5 = 80 MHz, which is
// BOARD_SYSCLK_HZ. Pin choices are in board.h.
// Reference: TM4C123GH6PM datasheet (System Control, GPIO, UART, uDMA).
#include "bsp/bsp.h"
#include "bsp/board.h"

#include <stdint.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_gpio.h"
#include "driverlib/sysctl.h"
#include "driverlib/udma.h"
#include "utils/uartstdio.h"



/* ---- Private data -------------------------------------------------------- */

// uDMA channel control table, shared by every driver that uses DMA.
// The controller requires it to sit on a 1024-byte boundary.
#pragma DATA_ALIGN(s_dma_table, 1024)
static uint8_t s_dma_table[1024];

// How long a new press must hold before it counts, in ms.
#define BSP_DEBOUNCE_MS 20U
// Number of buttons in bsp_button_t.
#define BSP_BUTTON_COUNT 2U
// Set once the current press has been reported by bsp_button_was_pressed(),
// cleared when the button is released.
static bool s_btn_reported[BSP_BUTTON_COUNT];

/* ---- Public API ---------------------------------------------------------- */

void init_system(void) {
    // 80 MHz from the PLL and the 16 MHz crystal. Must run before anything
    // that depends on the clock (delays, SPI, I2C, UART baud rates).
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);

    // Turn on the LED's port.
    SysCtlPeripheralEnable(BOARD_LED_PERIPH);

    while (!SysCtlPeripheralReady(BOARD_LED_PERIPH))
    {
    }

    // LED is a plain output. Starts off.
    GPIOPinTypeGPIOOutput(BOARD_LED_BASE, BOARD_LED_RED_PIN);
    GPIOPinWrite(BOARD_LED_BASE, BOARD_LED_RED_PIN, 0U);

    // Turn on the buttons' port.
    SysCtlPeripheralEnable(BOARD_BTN_PERIPH);

    while (!SysCtlPeripheralReady(BOARD_BTN_PERIPH))
    {
    }

    // SW2 is on PF0, which is locked at reset (datasheet, GPIO Commit
    // Control). Unlock the port, allow changes to the button pins, relock.
    HWREG(BOARD_BTN_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY;
    HWREG(BOARD_BTN_BASE + GPIO_O_CR) |= BOARD_BTN_SW1_PIN | BOARD_BTN_SW2_PIN;
    HWREG(BOARD_BTN_BASE + GPIO_O_LOCK) = 0U;

    // Buttons are inputs with internal pull-ups: a press pulls the pin low.
    GPIOPinTypeGPIOInput(BOARD_BTN_BASE, BOARD_BTN_SW1_PIN | BOARD_BTN_SW2_PIN);
    GPIOPadConfigSet(BOARD_BTN_BASE, BOARD_BTN_SW1_PIN | BOARD_BTN_SW2_PIN,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);

    // Debug UART: UART0 on PA0/PA1, the LaunchPad's USB virtual COM port.
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);

    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA))
    {
    }

    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);

    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_UART0))
    {
    }

    // Connect PA0 (RX) and PA1 (TX) to UART0.
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    // Send UARTprintf() output to UART0, clocked from the system clock.
    UARTStdioConfig(0U, BOARD_DEBUG_UART_BAUD, SysCtlClockGet());
}

// SysCtlDelay() takes 3 cycles per loop: 80 MHz / 3 / 1000 = 26667 loops per ms.
void bsp_delay_ms(uint32_t ms)
{
    while(ms > 0U)
    {
        SysCtlDelay(26667U);
        ms--;
    }
}

// 80 MHz / 3 / 1,000,000 = 26.7, rounded up to 27 loops per us.
void bsp_delay_us(uint32_t us)
{
    while (us > 0U)
    {
        SysCtlDelay(27U);
        us--;
    }
}

void bsp_udma_init(void)
{
    // Every DMA driver calls this from its own init: only set up once.
    static uint8_t initialized = 0;
    if (initialized ==0)
    {
        // Only one uDMA controller, so there is no instance number.
        SysCtlPeripheralEnable(SYSCTL_PERIPH_UDMA);

        while(!SysCtlPeripheralReady(SYSCTL_PERIPH_UDMA))
        {
        }

        // Turn the controller on and give it the shared channel control table.
        uDMAEnable();
        uDMAControlBaseSet(s_dma_table);
        initialized = 1;

    }
}


void bsp_led_on(void)
{
    // Writing the pin's mask drives it high.
    GPIOPinWrite(BOARD_LED_BASE, BOARD_LED_RED_PIN, BOARD_LED_RED_PIN);
}

void bsp_led_off(void)
{
    GPIOPinWrite(BOARD_LED_BASE, BOARD_LED_RED_PIN, 0U);
}

bool bsp_button_read(bsp_button_t button)
{
    uint8_t pin;

    // Map the button to its pin.
    if (button == BSP_BUTTON_SW1)
    {
        pin = BOARD_BTN_SW1_PIN;
    }
    else if (button == BSP_BUTTON_SW2)
    {
        pin = BOARD_BTN_SW2_PIN;
    }
    else
    {
        return false;
    }

    // Pull-up: a pressed button reads 0.
    return GPIOPinRead(BOARD_BTN_BASE, pin) == 0;
}

bool bsp_button_was_pressed(bsp_button_t button)
{
    if ((uint32_t)button >= BSP_BUTTON_COUNT)
    {
        return false;
    }

    // Released: clear the flag so the next press can be reported.
    if (!bsp_button_read(button))
    {
        s_btn_reported[button] = false;
        return false;
    }

    // This press was already reported: wait for a release.
    if (s_btn_reported[button])
    {
        return false;
    }

    // New press: wait out the contact bounce, then check it is still down.
    bsp_delay_ms(BSP_DEBOUNCE_MS);

    if (!bsp_button_read(button))
    {
        return false;
    }

    s_btn_reported[button] = true;
    return true;
}
