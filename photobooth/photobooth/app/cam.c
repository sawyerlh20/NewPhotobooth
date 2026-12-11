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
        { .resolution = HM01B0_RES_164X122, .flip_horizontal = false,
          .flip_vertical = false };

//display stat
st7735_status_t Display_Status;
uint16_t display_row[ST7735_WIDTH];


// Printer status
mc582h_status_t Printer_Status;
// Printer image dimensions
#define PRINTER_WIDTH       160U
#define PRINTER_HEIGHT      122U
#define PRINTER_WIDTH_BYTES (PRINTER_WIDTH / 8U)

// 1 bit per pixel, packed into bytes
uint8_t printer_image[PRINTER_WIDTH_BYTES * PRINTER_HEIGHT];

void appstartup(void)
{
    // Initialize application hardware and peripherals
    camsetup();
    displaysetup();
        // printer setup later
    printersetup();
}

void camsetup(void)
{
    hm01b0_frame_info_t Cam_Info;

    Cam_Status = hm01b0_init(&Cam_Config);

    if (Cam_Status != HM01B0_OK)
    {
        return;
    }

    Cam_Status = hm01b0_measure(&Cam_Info);

    if (Cam_Status != HM01B0_OK)
    {
        return;
    }
}

void trytocapture(void)
{
    // Capture a complete image
    Cam_Status = hm01b0_capture_rows(0U,
    IMAGE_HEIGHT,
                                     image_buffer, sizeof(image_buffer));

    if (Cam_Status != HM01B0_OK)
    {
        // Handle capture failure
        return;
    }
}

void displaysetup(void)
{
    Display_Status = st7735_init();

    if (Display_Status != ST7735_OK)
    {
        // Handle display initialization failure
        return;
    }
}

st7735_status_t displayimage(void)
{
    uint16_t x, y;
    uint8_t gray;

    // Select the area where the image will be displayed
    Display_Status = st7735_window(
        0U, 0U,
        ST7735_WIDTH,
        IMAGE_HEIGHT
    );

    if (Display_Status != ST7735_OK)
    {
        return Display_Status;
    }

    // Process one row at a time
    for (y = 0U; y < IMAGE_HEIGHT; y++)
    {
        for (x = 0U; x < ST7735_WIDTH; x++)
        {
            // Read grayscale pixel.
            // Skip two columns on the left to crop the image.
            gray = image_buffer[(y * IMAGE_WIDTH) + x + 2U];

            // Convert grayscale to RGB565
            display_row[x] = ST7735_RGB(gray, gray, gray);
        }

        // Send the converted row to the display
        Display_Status = st7735_write_pixels(
            display_row,
            ST7735_WIDTH
        );

        if (Display_Status != ST7735_OK)
        {
            st7735_end();
            return Display_Status;
        }
    }

    // Finish the display transfer
    st7735_end();

    return ST7735_OK;
}


void printersetup(void)
{
    Printer_Status = mc582h_init();

    if (Printer_Status != MC582H_OK)
    {
        // Handle printer initialization failure
        return;
    }
}

void convert_printer_image(void)
{
    uint16_t x, y;
    uint8_t gray;
    uint32_t byte_index;
    uint8_t bit_position;

    // Clear printer image buffer
    for (uint32_t i = 0U; i < sizeof(printer_image); i++)
    {
        printer_image[i] = 0U;
    }

    for (y = 0U; y < PRINTER_HEIGHT; y++)
    {
        for (x = 0U; x < PRINTER_WIDTH; x++)
        {
            // Crop two columns from the left of camera image
            gray = image_buffer[(y * IMAGE_WIDTH) + x + 2U];

            byte_index = (y * PRINTER_WIDTH_BYTES) + (x / 8U);

            // Bit 7 represents the leftmost pixel
            bit_position = 7U - (x % 8U);

            // Convert grayscale to black or white
            if (gray < 128U)
            {
                printer_image[byte_index] |= (1U << bit_position);
            }
        }
    }
}

mc582h_status_t trytoprint(void) {
    // Convert camera image into 1-bit printer format
    convert_printer_image();

    // Send image to printer
    Printer_Status = mc582h_print_raster(
        printer_image,
        PRINTER_WIDTH_BYTES,
        PRINTER_HEIGHT
    );

    if (Printer_Status != MC582H_OK)
    {
        return Printer_Status;
    }

    // Feed paper
    Printer_Status = mc582h_feed(3U);

    if (Printer_Status != MC582H_OK)
    {
        return Printer_Status;
    }

    // Cut paper
    Printer_Status = mc582h_cut(0U);

    return Printer_Status;
}





