/**
 * @file    main.c
 * @brief   Photobooth entry point.
 */
#include <stdint.h>
#include <stdbool.h>

#include "app/cam.h"
#include "bsp/board.h"
#include "bsp/bsp.h"

int main(void)
{
    bsp_button_t Left_PB;
    bsp_button_t Right_PB;

    init_system();
    bsp_udma_init();
    appstartup();

    for (;;)
    {
        trytocapture();
        displayimage();

        // Read buttons
        Left_PB = bsp_button_read(BSP_BUTTON_SW1);
        Right_PB = bsp_button_read(BSP_BUTTON_SW2);

        if (Right_PB == 1)
        {
            bsp_led_on(BOARD_LED_RED_PIN); //might have to change pin
            //void escalateLEDS(void)
            //trytocapture();
            trytoprint();

        }
    }
}
