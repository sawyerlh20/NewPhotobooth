
/*
 * cam.c
 *
 * Created on: Dec 3, 2026
 * Author: hazardsl
 */

// Include camera, printer, and display drivers
#include "hm01b0/hm01b0.h"
#include "mc582h/mc582h.h"
#include "st7735/st7735.h"

#define IMAGE_WIDTH  164U
#define IMAGE_HEIGHT 122U

// Image storage
uint8_t image_buffer[IMAGE_WIDTH * IMAGE_HEIGHT];

// Camera configuration and status
hm01b0_status_t Cam_Status;

hm01b0_config_t Cam_Config =
{
    .resolution = HM01B0_RES_164X122,
    .flip_horizontal = false,
    .flip_vertical = false
};

void appstartup(void)
{
    // Initialize application hardware and peripherals
}

void camsetup(void)
{
    // Initialize camera hardware and configure sensor
    Cam_Status = hm01b0_init(&Cam_Config);

    if (Cam_Status != HM01B0_OK)
    {
        // Handle camera initialization failure
    }
}

void trytocapture(void)
{
    // Capture a complete image
    Cam_Status = hm01b0_capture_rows(
        0U,
        IMAGE_HEIGHT,
        image_buffer,
        sizeof(image_buffer)
    );

    if (Cam_Status != HM01B0_OK)
    {
        // Handle capture failure
    }
}


int getinput
{ //call bsp.userinput

if (bsp.userinput = 112)
{
    do this
}

else if (bsp.userinput = 113
        {
            do that
        })

else
{
    please wait
}

status = userinput

}
