/*
 * cam.c
 *
 *  Created on: Dec 3, 2026
 *      Author: hazardsl
 */
//Your photobooth application: what happens when a button is pressed, how a camera image is shown on the display and turned into something the printer can print.
//structure
//handle user PB input

//


//call drivers
#include "hm01b0/hm01b0.h"
#include "mc582h/mc582h.h"
#include "st7735/st7735.h"

void appstartup(void)
{
    //bsp.initStuff
}
void camsetup(void) {

    //start by making status and config vars
    hm01b0_status_t Cam_Status;

    hm01m0_config_t Cam_Config = {
        .resolution = HM01B0_RES_164X122,
        .flip_horizontal = false,
        .flip_vertical = false
    };

    //Init cam

    Cam_Status = hm01b0_init(&Cam_Config);
    //Hardware Setup
    i2c_setup(); /** Set up the camera's I2C module as a master, and its two pins. */
    pixel_bus_setup(); /** Configure the pixel bus (D0..D3, PCLK, HREF) and VSYNC pins as inputs. */
    cycle_timer_setup(); /** Start the timer that cycle_count() reads. */
    apply_resolution(); /** Write the resolution-dependent registers and apply them. */

    //pixel capture setup
    dma_trigger_setup(); /** Route PCLK edges to a uDMA channel. Done once, at init. */
    */
    hm01b0_init(); //contains i2c, pixel bus, cycle timer, dma trigger setup. applies resolution



}

void startdisplay(void)
{
    if(cam.ready) {
        //cam.loadbitsbyarrayintoDMA
        for (int i = 0; )
        //cam.loadbitsbyarrayintoDMA
        //uc.sendarray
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
