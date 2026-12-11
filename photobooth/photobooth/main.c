/**
 * @file    main.c
 * @brief   Photobooth entry point.
 */
#include <stdint.h>
#include <stdbool.h>

#include "app/cam.h"

int main(void)
{
    /* TODO: initialise the board, then everything else your photobooth
     * needs, then run the main loop (driven by the buttons). */
    appstartup();

    for (;;)
    {
        // Capture an image
        if (PB_RIGHT == 1)
        {

            trytocapture();

            // Display the captured image
            displayimage();
            trytoprint();
        }
    }
}
