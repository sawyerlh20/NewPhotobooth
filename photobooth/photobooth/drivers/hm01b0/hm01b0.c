/**
 * @file    hm01b0.c
 * @brief   HM01B0 camera driver for the TM4C123 (see hm01b0.h).
 *
 * Sections
 *  1. Configuration constants and the register table
 *  2. I2C register access
 *  3. Hardware setup (I2C, GPIO)
 *  4. Pixel capture (the timing-critical part)
 *  5. Public API
 */
#include "drivers/hm01b0/hm01b0.h"
#include "drivers/hm01b0/hm01b0_regs.h"

#include <stddef.h>

#include "bsp/board.h"
#include "bsp/bsp.h"

#include "inc/hw_types.h"
#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/i2c.h"
#include "driverlib/interrupt.h"
#include "driverlib/timer.h"
#include "driverlib/udma.h"

/* ========================================================================== */
/* 1. Configuration                                                           */
/* ========================================================================== */

/**
 * Nibble order on the 4-bit bus. OSC_CLK_DIV bit 3 = 0 selects "LSB first":
 * the low nibble arrives first. Confirmed on hardware (a real scene is
 * smooth with 1, noise with 0).
 */
#define HM01B0_LOW_NIBBLE_FIRST     (1)

/*
 * Line and frame lengths, in pixels / lines. With PCLK ~6 MHz (2 edges per
 * pixel) one line period is LINE_LEN / 3 MHz:
 *   164x122: 215 -> 72 us per line, 176 lines -> 12.6 ms per frame (~80 fps)
 *   324x244: 376 -> 125 us per line, 260 lines -> 33 ms per frame (~30 fps)
 * A pixel is packed in the line AFTER it is captured, so packing a whole
 * line must finish within one HREF-high time (54 us / 108 us): easy.
 * Minimums measured by PicoHM01B0: 376 / 260 full, 215 / 172 binned.
 */
#define HM01B0_LINE_LEN_FULL        (376U)
#define HM01B0_FRAME_LEN_FULL       (260U)
#define HM01B0_LINE_LEN_BINNED      (215U)
#define HM01B0_FRAME_LEN_BINNED     (176U)

/** Loop iterations to wait for a sync edge (~10 cycles each, ~1 s total). */
#define HM01B0_SYNC_TIMEOUT_LOOPS   (8000000UL)

/** Loop iterations to wait for an I2C transfer (~100 kHz bus). */
#define HM01B0_I2C_TIMEOUT_LOOPS    (100000UL)

/** Extra attempts (each after a bus recovery) before an I2C call fails. */
#define HM01B0_I2C_RETRIES          (2U)

/** Time the sensor needs after a soft reset (longer than one frame). */
#define HM01B0_RESET_DELAY_MS       (200U)

/** Port E is the uDMA trigger on channel 14 (must match board.h). */
#define CAM_DMA_CHANNEL             UDMA_CH14_GPIOE
#define CAM_GPIO_INT                INT_GPIOE

/** Timer used to count CPU cycles. */
#define CAM_TIMER_PERIPH            SYSCTL_PERIPH_WTIMER5
#define CAM_TIMER_BASE              WTIMER5_BASE

/** One register write in an init table. */
typedef struct
{
    uint16_t reg;
    uint8_t  value;
} hm01b0_reg_entry_t;

/*
 * Common register settings. Image-quality values are Arducam's tuning for
 * this module (RPI-Pico-Cam/rp2040_hm01b0/arducam/hm01b0_init.h).
 * Interface values (bus width, clock source, polarity) are set for a
 * 4-bit bus - see hm01b0_regs.h.
 * Resolution-dependent registers are written separately (s_res_*).
 */
static const hm01b0_reg_entry_t s_init_regs[] =
{
    { HM01B0_REG_MODE_SELECT,      0x00U },  /* standby while configuring  */
    { HM01B0_REG_BLC_TGT,          0x08U },
    { HM01B0_REG_BLC2_TGT,         0x08U },
    { 0x3044U,                     0x0AU },  /* analog tuning (Himax)      */
    { 0x3045U,                     0x00U },
    { 0x3047U,                     0x0AU },
    { 0x3050U,                     0xC0U },
    { 0x3051U,                     0x42U },
    { 0x3052U,                     0x50U },
    { 0x3053U,                     0x00U },
    { 0x3054U,                     0x03U },
    { 0x3055U,                     0xF7U },
    { 0x3056U,                     0xF8U },
    { 0x3057U,                     0x29U },
    { 0x3058U,                     0x1FU },
    { 0x3064U,                     0x00U },
    { 0x3065U,                     0x04U },
    { HM01B0_REG_BLC_CFG,          0x43U },
    { 0x1001U,                     0x40U },
    { 0x1002U,                     0x32U },
    { 0x0350U,                     0x7FU },
    { HM01B0_REG_BLI_EN,           0x01U },
    { HM01B0_REG_DPC_CTRL,         0x00U },
    { 0x1009U,                     0xA0U },
    { 0x100AU,                     0x60U },
    { 0x100BU,                     0x90U },
    { 0x100CU,                     0x40U },
    { 0x3022U,                     0x01U },  /* advance VSYNC              */
    { HM01B0_REG_STATISTIC_CTRL,   0x07U },
    { 0x2003U,                     0x00U },  /* AE window                  */
    { 0x2004U,                     0x1CU },
    { 0x2007U,                     0x00U },
    { 0x2008U,                     0x58U },
    { 0x200BU,                     0x00U },
    { 0x200CU,                     0x7AU },
    { 0x200FU,                     0x00U },
    { 0x2010U,                     0xB8U },
    { 0x2013U,                     0x00U },
    { 0x2014U,                     0x58U },
    { 0x2017U,                     0x00U },
    { 0x2018U,                     0x9BU },
    { HM01B0_REG_AE_CTRL,          0x01U },  /* auto exposure on           */
    { HM01B0_REG_AE_TARGET_MEAN,   0x5FU },
    { 0x2102U,                     0x0AU },
    { 0x2103U,                     0x03U },
    { 0x2104U,                     0x05U },
    { 0x2107U,                     0x02U },
    { 0x2108U,                     0x03U },
    { 0x2109U,                     0x03U },
    { 0x210AU,                     0x00U },
    { 0x210BU,                     0x80U },
    { 0x210CU,                     0x40U },
    { 0x210DU,                     0x20U },
    { 0x210EU,                     0x03U },  /* flicker control            */
    { 0x210FU,                     0x00U },
    { 0x2110U,                     0x85U },
    { 0x2111U,                     0x00U },
    { 0x2112U,                     0xA0U },
    { HM01B0_REG_MD_CTRL,          0x00U },  /* motion detection off       */
    { HM01B0_REG_SIX_BIT_MODE_EN,  0x70U },  /* 8-bit pixels               */
    { HM01B0_REG_BIT_CONTROL,      HM01B0_BIT_CONTROL_4BIT },
    { HM01B0_REG_OSC_CLK_DIV,      HM01B0_OSC_CLK_DIV_VALUE },
    { HM01B0_REG_CLK_SOURCE,       HM01B0_CLK_SOURCE_EXTERNAL },
    { HM01B0_REG_PCLK_POLARITY,    HM01B0_PCLK_RISING },
    { HM01B0_REG_TEST_PATTERN_MODE, 0x00U }
};

#define HM01B0_INIT_REG_COUNT \
    ((uint32_t)(sizeof(s_init_regs) / sizeof(s_init_regs[0])))

/* ---- Driver state -------------------------------------------------------- */

static bool            s_bus_ready   = false;  /* I2C usable              */
static bool            s_initialised = false;  /* sensor configured       */
static hm01b0_config_t s_config;

/* ========================================================================== */
/* 2. I2C register access                                                     */
/* ========================================================================== */

/**
 * Wait for the current I2C operation to finish and check for errors.
 * @return HM01B0_OK, HM01B0_ERR_TIMEOUT or HM01B0_ERR_I2C
 */
static hm01b0_status_t i2c_wait(void)
{
    hm01b0_status_t status = HM01B0_ERR_TIMEOUT;
    uint32_t loops = HM01B0_I2C_TIMEOUT_LOOPS;

    // give flag time to settle
    SysCtlDelay(20U);

    // Wait for the transfer to finish, or give up after the timeout
    while (I2CMasterBusy(BOARD_CAM_I2C_BASE) && (loops > 0U))
    {
        loops--;
    }

    // Finished in time: check for a missing ACK or lost arbitration
    if (loops > 0U)
    {
        if (I2CMasterErr(BOARD_CAM_I2C_BASE) == I2C_MASTER_ERR_NONE)
        {
            status = HM01B0_OK;
        }
        else
        {
            status = HM01B0_ERR_I2C;
        }
    }

    return status;
}

/**
 * Start a write to the camera and send the 16-bit register address, high
 * byte first. If keep_bus is true, do NOT end the transfer (a data byte
 * follows); otherwise finish it with a STOP.
 */
static hm01b0_status_t i2c_send_reg_addr(uint16_t reg, bool keep_bus)
{
    hm01b0_status_t status;

    // High byte
    // Address the camera for a write
    I2CMasterSlaveAddrSet(BOARD_CAM_I2C_BASE, HM01B0_I2C_ADDR, false);
    // Load the high byte of the register address
    I2CMasterDataPut(BOARD_CAM_I2C_BASE, (uint8_t)(reg >> 8U));
    // Send START, the camera address, then the byte
    I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_BURST_SEND_START);
    status = i2c_wait();

    // Low byte, only if the high byte went through
    if (status == HM01B0_OK)
    {
        // Load the low byte of the register address
        I2CMasterDataPut(BOARD_CAM_I2C_BASE, (uint8_t)(reg & 0xFFU));
        if (keep_bus)
        {
            // Send it and keep the bus: a data byte follows
            I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_BURST_SEND_CONT);
        }
        else
        {
            // Send it and end the transfer with STOP
            I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_BURST_SEND_FINISH);
        }
        status = i2c_wait();
    }

    // Send a STOP if something went wrong
    if (status != HM01B0_OK)
    {
        I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        (void)i2c_wait();
    }

    return status;
}

/**
 * Free a bus that a slave is holding.
 *
 * If SCL glitches (noise from the fast pixel-clock wires, or an MCU reset in
 * the middle of a transfer), the sensor can lose count of the bits and keep
 * SDA low while it waits for clocks that never come. The master then reports
 * "arbitration lost" on every transfer, forever (the camera is not reset when
 * the MCU is). The fix from the I2C spec (UM10204 sec. 3.1.16): clock SCL by
 * hand until the slave releases SDA (at most 9 clocks), then send a STOP.
 */
static void i2c_bus_recover(void)
{
    uint32_t i;

    // Use the pins as normal GPIO. SDA is an input so it can be read.
    GPIOPinTypeGPIOInput(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SDA_PIN);
    // Open drain for external pull-up
    GPIOPinTypeGPIOOutputOD(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN);
    GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN,
                 BOARD_CAM_I2C_SCL_PIN);
    bsp_delay_us(5U);

    // Clock SCL until SDA goes high, 9 clocks max
    for (i = 0U; (i < 9U) &&
                 (GPIOPinRead(BOARD_CAM_I2C_GPIO_BASE,
                              BOARD_CAM_I2C_SDA_PIN) == 0); i++)
    {
        GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN, 0U);
        bsp_delay_us(5U);
        GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN,
                     BOARD_CAM_I2C_SCL_PIN);
        bsp_delay_us(5U);
    }

    // STOP: SDA goes from low to high while SCL is high.
    GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN, 0U);
    bsp_delay_us(5U);
    GPIOPinTypeGPIOOutputOD(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SDA_PIN);
    GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SDA_PIN, 0U);
    bsp_delay_us(5U);
    GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN,
                 BOARD_CAM_I2C_SCL_PIN);
    bsp_delay_us(5U);
    GPIOPinWrite(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SDA_PIN,
                 BOARD_CAM_I2C_SDA_PIN);
    bsp_delay_us(5U);

    // Give the pins back and restart the I2C module (100 kHz).
    GPIOPinTypeI2CSCL(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SCL_PIN);
    GPIOPinTypeI2C(BOARD_CAM_I2C_GPIO_BASE, BOARD_CAM_I2C_SDA_PIN);
    SysCtlPeripheralReset(BOARD_CAM_I2C_PERIPH);
    // Make sure the I2C periph is ready before continuing
    while (!SysCtlPeripheralReady(BOARD_CAM_I2C_PERIPH))
    {
    }
    I2CMasterInitExpClk(BOARD_CAM_I2C_BASE, BOARD_SYSCLK_HZ, false);
}

/** One write attempt, no recovery: register address, then one data byte. */
static hm01b0_status_t i2c_write_once(uint16_t reg, uint8_t value)
{
    // Send the register address and keep the bus for the data byte
    hm01b0_status_t status = i2c_send_reg_addr(reg, true);

    if (status == HM01B0_OK)
    {
        // Load the data byte
        I2CMasterDataPut(BOARD_CAM_I2C_BASE, value);
        // Send it and end the transfer with STOP
        I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_BURST_SEND_FINISH);
        status = i2c_wait();
    }
    return status;
}

/** One read attempt, no recovery: write the register address (with a
 *  STOP), then a separate 1-byte read. */
static hm01b0_status_t i2c_read_once(uint16_t reg, uint8_t *value)
{
    // Send the register address, then STOP
    hm01b0_status_t status = i2c_send_reg_addr(reg, false);

    if (status == HM01B0_OK)
    {
        // Address the camera for a read
        I2CMasterSlaveAddrSet(BOARD_CAM_I2C_BASE, HM01B0_I2C_ADDR, true);
        // Read one byte: START, address, byte, then STOP
        I2CMasterControl(BOARD_CAM_I2C_BASE, I2C_MASTER_CMD_SINGLE_RECEIVE);
        status = i2c_wait();
        if (status == HM01B0_OK)
        {
            // Copy the byte out
            *value = (uint8_t)I2CMasterDataGet(BOARD_CAM_I2C_BASE);
        }
    }
    return status;
}

hm01b0_status_t hm01b0_write_reg(uint16_t reg, uint8_t value)
{
    hm01b0_status_t status = HM01B0_ERR_NOT_INIT;
    uint32_t attempt;

    if (s_bus_ready)
    {
        // First try
        status = i2c_write_once(reg, value);
        // On failure, free the bus and try again (up to HM01B0_I2C_RETRIES times)
        for (attempt = 0U; (attempt < HM01B0_I2C_RETRIES) &&
                           (status != HM01B0_OK); attempt++)
        {
            i2c_bus_recover();
            status = i2c_write_once(reg, value);
        }
    }
    return status;
}

hm01b0_status_t hm01b0_read_reg(uint16_t reg, uint8_t *value)
{
    hm01b0_status_t status = HM01B0_ERR_NOT_INIT;
    uint32_t attempt;

    if (value == NULL)
    {
        status = HM01B0_ERR_PARAM;
    }
    else if (s_bus_ready)
    {
        // First try
        status = i2c_read_once(reg, value);
        // On failure, free the bus and try again (up to HM01B0_I2C_RETRIES times)
        for (attempt = 0U; (attempt < HM01B0_I2C_RETRIES) &&
                           (status != HM01B0_OK); attempt++)
        {
            i2c_bus_recover();
            status = i2c_read_once(reg, value);
        }
    }
    else
    {
        // status is already HM01B0_ERR_NOT_INIT
    }
    return status;
}

/** Write a 16-bit value to a high/low register pair. */
static hm01b0_status_t write_reg16(uint16_t reg_high, uint16_t value)
{
    hm01b0_status_t status;

    // High byte to reg_high
    status = hm01b0_write_reg(reg_high, (uint8_t)(value >> 8U));
    if (status == HM01B0_OK)
    {
        // Low byte to the next register
        status = hm01b0_write_reg((uint16_t)(reg_high + 1U),
                                  (uint8_t)(value & 0xFFU));
    }
    return status;
}

/* ========================================================================== */
/* 3. Hardware setup                                                          */
/* ========================================================================== */

/** Set up the camera's I2C module as a master, and its two pins. */
static void i2c_setup(void)
{
    // Turn on the GPIO port and wait until it is ready
    SysCtlPeripheralEnable(BOARD_CAM_I2C_GPIO_PERIPH);
    while (!SysCtlPeripheralReady(BOARD_CAM_I2C_GPIO_PERIPH))
    {
    }
    // Turn on the I2C module and wait until it is ready
    SysCtlPeripheralEnable(BOARD_CAM_I2C_PERIPH);
    while (!SysCtlPeripheralReady(BOARD_CAM_I2C_PERIPH))
    {
    }

    // Connect SCL and SDA to the I2C module
    GPIOPinConfigure(BOARD_CAM_I2C_SCL_MUX);
    GPIOPinConfigure(BOARD_CAM_I2C_SDA_MUX);

    // Free a stuck bus. This also sets the pin types and starts the I2C module.
    i2c_bus_recover();
}

/** Configure the pixel bus (D0..D3, PCLK, HREF) and VSYNC pins as inputs. */
static void pixel_bus_setup(void)
{
    // Turn on the pixel bus port and wait until it is ready
    SysCtlPeripheralEnable(BOARD_CAM_DATA_PERIPH);
    while (!SysCtlPeripheralReady(BOARD_CAM_DATA_PERIPH))
    {
    }
    // Turn on the VSYNC port and wait until it is ready
    SysCtlPeripheralEnable(BOARD_CAM_VSYNC_PERIPH);
    while (!SysCtlPeripheralReady(BOARD_CAM_VSYNC_PERIPH))
    {
    }

    // D0..D3, PCLK, HREF and VSYNC are all inputs
    GPIOPinTypeGPIOInput(BOARD_CAM_DATA_BASE, BOARD_CAM_D_MASK |
                         BOARD_CAM_PCLK_PIN | BOARD_CAM_HREF_PIN);
    GPIOPinTypeGPIOInput(BOARD_CAM_VSYNC_BASE, BOARD_CAM_VSYNC_PIN);
}

/** Start the timer that cycle_count() reads. */
static void cycle_timer_setup(void)
{
    // Turn on the wide timer and wait until it is ready
    SysCtlPeripheralEnable(CAM_TIMER_PERIPH);
    while (!SysCtlPeripheralReady(CAM_TIMER_PERIPH))
    {
    }
    // Use timer A on its own, counting up and starting over when it wraps
    TimerConfigure(CAM_TIMER_BASE,
                   TIMER_CFG_SPLIT_PAIR | TIMER_CFG_A_PERIODIC_UP);
    // Count through the full 32-bit range
    TimerLoadSet(CAM_TIMER_BASE, TIMER_A, 0xFFFFFFFFU);
    // Start counting, one count per system clock cycle
    TimerEnable(CAM_TIMER_BASE, TIMER_A);
}

/** Write the resolution-dependent registers and apply them. */
static hm01b0_status_t apply_resolution(const hm01b0_config_t *config)
{
    hm01b0_status_t status;
    uint16_t line_len;
    uint16_t frame_len;
    uint8_t  readout;
    uint8_t  binning;
    uint8_t  sync_shift;
    uint8_t  orientation = 0U;

    // Pick the timing and readout for the resolution
    if (config->resolution == HM01B0_RES_164X122)
    {
        line_len   = HM01B0_LINE_LEN_BINNED;
        frame_len  = HM01B0_FRAME_LEN_BINNED;
        readout    = 0x03U;      // skip every other pixel / line
        binning    = 0x03U;      // 2x2 binning
        sync_shift = 0x03U;
    }
    else
    {
        // Full 324x244 window
        line_len   = HM01B0_LINE_LEN_FULL;
        frame_len  = HM01B0_FRAME_LEN_FULL;
        readout    = 0x01U;
        binning    = 0x00U;
        sync_shift = 0x01U;
    }

    // Mirror bit (0) and flip bit (1)
    if (config->flip_horizontal)
    {
        orientation |= 0x01U;
    }
    if (config->flip_vertical)
    {
        orientation |= 0x02U;
    }

    // Line length, in pixel clocks
    status = write_reg16(HM01B0_REG_LINE_LEN_PCK_H, line_len);
    if (status == HM01B0_OK)
    {
        // Frame length, in lines
        status = write_reg16(HM01B0_REG_FRAME_LEN_LINES_H, frame_len);
    }
    if (status == HM01B0_OK)
    {
        // Exposure longer than (frame lines - 2) makes the sensor drop frames
        status = write_reg16(HM01B0_REG_MAX_INTG_H, (uint16_t)(frame_len - 2U));
    }
    if (status == HM01B0_OK)
    {
        // Use the 324x244 window
        status = hm01b0_write_reg(HM01B0_REG_QVGA_WIN_EN, 0x01U);
    }
    if (status == HM01B0_OK)
    {
        // Column readout
        status = hm01b0_write_reg(HM01B0_REG_READOUT_X, readout);
    }
    if (status == HM01B0_OK)
    {
        // Row readout
        status = hm01b0_write_reg(HM01B0_REG_READOUT_Y, readout);
    }
    if (status == HM01B0_OK)
    {
        // Binning on or off
        status = hm01b0_write_reg(HM01B0_REG_BINNING_MODE, binning);
    }
    if (status == HM01B0_OK)
    {
        // Line and frame sync timing
        status = hm01b0_write_reg(HM01B0_REG_VSYNC_HSYNC_SHIFT, sync_shift);
    }
    if (status == HM01B0_OK)
    {
        // Mirror / flip
        status = hm01b0_write_reg(HM01B0_REG_IMAGE_ORIENTATION, orientation);
    }
    if (status == HM01B0_OK)
    {
        // Apply all the changes above at once
        status = hm01b0_write_reg(HM01B0_REG_GRP_PARAM_HOLD, 0x01U);
    }
    return status;
}

/* ========================================================================== */
/* 4. Pixel capture                                                           */
/* ========================================================================== */

/*
 * How a line is captured
 * ----------------------
 * PCLK is far too fast for the CPU to poll, so every PCLK edge must trigger
 * a uDMA transfer that copies D0..D3 into s_samples. The CPU only watches
 * HREF (line valid) and VSYNC (frame valid) to know where lines and frames
 * start and end.
 *
 *  - A line is turned into pixels during the NEXT line, while the DMA is
 *    idle. So one frame captures every other row, and a whole image takes
 *    two frames ("passes"): even rows, then odd rows.
 *  - Each line should give exactly 2 x width samples (2 nibbles per pixel).
 */

/** DMA transfer size: more than one line, so extra edges show up as errors. */
#define CAM_DMA_MAX         ((2U * HM01B0_FULL_WIDTH) + 16U)
/** Times a pass is repeated after a line with the wrong sample count. */
#define HM01B0_MAX_ATTEMPTS (3U)

/** DMA destination: one line of raw nibbles (one per byte). 664 bytes. */
static uint8_t s_samples[CAM_DMA_MAX];

static bool href_high(void)
{
    return (GPIOPinRead(BOARD_CAM_DATA_BASE, BOARD_CAM_HREF_PIN) != 0);
}

static bool vsync_high(void)
{
    return (GPIOPinRead(BOARD_CAM_VSYNC_BASE, BOARD_CAM_VSYNC_PIN) != 0);
}

/** Current CPU cycle count (for hm01b0_measure). */
static uint32_t cycle_count(void)
{
    return TimerValueGet(CAM_TIMER_BASE, TIMER_A);
}

/** Route PCLK edges to a uDMA channel. Done once, at init. */
static void dma_trigger_setup(void)
{
    // Turn on the shared uDMA controller (only the first call does anything)
    bsp_udma_init();

    // Give the channel to GPIO port E
    uDMAChannelAssign(CAM_DMA_CHANNEL);
    // Clear all channel options
    uDMAChannelAttributeDisable(CAM_DMA_CHANNEL, UDMA_ATTR_ALL);
    // High priority, so no PCLK edge is missed
    uDMAChannelAttributeEnable(CAM_DMA_CHANNEL, UDMA_ATTR_HIGH_PRIORITY);
    // One byte per request, from one fixed address into an incrementing buffer
    uDMAChannelControlSet(CAM_DMA_CHANNEL | UDMA_PRI_SELECT,
                          UDMA_SIZE_8 | UDMA_SRC_INC_NONE |
                          UDMA_DST_INC_8 | UDMA_ARB_1);

    // Keep the port interrupt off in the NVIC, so no handler runs
    IntDisable(CAM_GPIO_INT);
    // Detect rising edges on PCLK
    GPIOIntTypeSet(BOARD_CAM_DATA_BASE, BOARD_CAM_PCLK_PIN, GPIO_RISING_EDGE);
    // Let each PCLK edge request a DMA transfer
    GPIODMATriggerEnable(BOARD_CAM_DATA_BASE, BOARD_CAM_PCLK_PIN);
    // Unmask the PCLK edge in the GPIO module
    GPIOIntEnable(BOARD_CAM_DATA_BASE, BOARD_CAM_PCLK_PIN);
}

/** Start collecting samples into s_samples. Call while HREF is low. */
static void dma_arm(void)
{
    // Copy up to CAM_DMA_MAX samples into s_samples.
    // The source address reads only the D0..D3 pins of the port.
    uDMAChannelTransferSet(CAM_DMA_CHANNEL | UDMA_PRI_SELECT, UDMA_MODE_BASIC,
                           (void *)(BOARD_CAM_DATA_BASE +
                                    (BOARD_CAM_D_MASK << 2U)),
                           s_samples, CAM_DMA_MAX);
    // Clear any old PCLK edge
    GPIOIntClear(BOARD_CAM_DATA_BASE, BOARD_CAM_PCLK_PIN);
    // Start: from now on each PCLK edge copies one sample
    uDMAChannelEnable(CAM_DMA_CHANNEL);
}

/** Stop the DMA. @return number of samples it collected. */
static uint32_t dma_stop(void)
{
    // Stop the channel
    uDMAChannelDisable(CAM_DMA_CHANNEL);
    // Samples taken = transfer size - transfers left
    return CAM_DMA_MAX - uDMAChannelSizeGet(CAM_DMA_CHANNEL | UDMA_PRI_SELECT);
}

/**
 * Wait until HREF reads @p level.
 * @param dma_running the DMA is collecting samples while we wait
 * @param frame_over  if not NULL, also stop (and set it) when VSYNC falls
 */
static hm01b0_status_t wait_href(bool level, bool dma_running,
                                 bool *frame_over)
{
    hm01b0_status_t status = HM01B0_ERR_TIMEOUT;
    uint32_t loops = HM01B0_SYNC_TIMEOUT_LOOPS;
    bool waiting = true;

    if (frame_over != NULL)
    {
        *frame_over = false;
    }

    // Poll until HREF matches, VSYNC falls, or time runs out
    while (waiting && (loops > 0U))
    {
        if (href_high() == level)
        {
            // HREF reached the level we want
            waiting = false;
            status  = HM01B0_OK;
        }
        else if ((frame_over != NULL) && (!vsync_high()))
        {
            // VSYNC fell: the frame is over
            waiting     = false;
            *frame_over = true;
            status      = HM01B0_OK;
        }
        else
        {
            if (dma_running)
            {
                // Pause so the CPU does not keep the bus from the DMA
                SysCtlDelay(4U);
            }
            loops--;
        }
    }
    return status;
}

/** Wait for the start of a frame: VSYNC low (blanking), then high. */
static hm01b0_status_t wait_frame_start(void)
{
    uint32_t loops = HM01B0_SYNC_TIMEOUT_LOOPS;

    // Wait for VSYNC low (blanking between frames)
    while (vsync_high() && (loops > 0U))
    {
        loops--;
    }
    // Then wait for VSYNC high (a new frame starts)
    while ((!vsync_high()) && (loops > 0U))
    {
        loops--;
    }
    return (loops > 0U) ? HM01B0_OK : HM01B0_ERR_TIMEOUT;
}

/** Turn the samples of one line into @p width pixels. */
static void pack_line(uint8_t *dst, uint16_t width)
{
    uint32_t x;
    uint32_t first;
    uint32_t second;

    for (x = 0U; x < (uint32_t)width; x++)
    {
        // First nibble of pixel x (sample 0 of the line is skipped)
        first = (uint32_t)s_samples[(2U * x) + 1U] & 0x0FU;
        if ((x + 1U) < (uint32_t)width)
        {
            // Second nibble is the next sample
            second = (uint32_t)s_samples[(2U * x) + 2U] & 0x0FU;
        }
        else
        {
            second = first;                  // last nibble is not captured
        }
        // Join the two nibbles into one 8-bit pixel
#if (HM01B0_LOW_NIBBLE_FIRST == 1)
        dst[x] = (uint8_t)((second << 4U) | first);
#else
        dst[x] = (uint8_t)((first << 4U) | second);
#endif
    }
}

/** What capture_frame() should collect. */
typedef struct
{
    uint16_t first_row;   /* first row to keep                               */
    uint16_t row_count;   /* rows to keep                                    */
    uint8_t *buffer;      /* row-major, row first_row at offset 0; NULL =
                             only count samples (hm01b0_measure)             */
    bool     full_frame;  /* keep going to the end of the frame              */
} capture_job_t;

/** Rows captured in pass @p pass: every other row, starting at first+pass. */
static bool row_wanted(const capture_job_t *job, uint32_t row, uint16_t pass)
{
    bool wanted = false;

    if ((row >= (uint32_t)job->first_row) &&
        (row < ((uint32_t)job->first_row + (uint32_t)job->row_count)))
    {
        wanted = (((row - (uint32_t)job->first_row) % 2U) == (uint32_t)pass);
    }
    return wanted;
}

/**
 * Capture one frame: rows of @p pass are DMA'd, then packed during the
 * following (not captured) line. Interrupts are off for up to one frame
 * (13 ms at 164x122, 33 ms at 324x244) so that line counting stays exact.
 */
static hm01b0_status_t capture_frame(const capture_job_t *job, uint16_t pass,
                                     hm01b0_frame_info_t *info)
{
    hm01b0_status_t status;
    const uint16_t width    = hm01b0_width();
    const uint32_t expected = 2U * (uint32_t)width;
    const uint32_t last_row = (uint32_t)job->first_row + (uint32_t)job->row_count;
    uint32_t row = 0U;
    uint32_t pending_row = 0U;
    uint32_t samples;
    uint32_t start = 0U;
    bool pending    = false;      // a captured line waits to be packed
    bool bad_line   = false;      // a line had the wrong sample count
    bool armed;
    bool frame_over = false;
    bool done       = false;
    bool ints_were_off;

    // Clear the measurements
    info->lines_per_frame = 0U;
    info->min_pixels  = 0xFFFFU;
    info->max_pixels  = 0U;
    info->line_cycles = 0U;
    info->pclk_edges  = 0U;

    // Interrupts off so no line is missed; remember if they were already off
    ints_were_off = IntMasterDisable();

    // Start at the beginning of a frame
    status = wait_frame_start();
    while ((status == HM01B0_OK) && (!done))
    {
        // Here HREF is low: the gap before line 'row'
        // Arm the DMA only for rows in this pass
        armed = row_wanted(job, row, pass);
        if (armed)
        {
            dma_arm();
        }

        // Wait for the line to start, or the frame to end
        status = wait_href(true, armed, &frame_over);
        if ((status != HM01B0_OK) || frame_over)
        {
            // Timed out or frame over: stop the DMA and finish
            if (armed)
            {
                (void)dma_stop();
            }
            done = true;
        }
        else
        {
            // Line started: note the time
            start = cycle_count();

            // The DMA is idle on this line (never two rows in a row), so
            // this is the time to pack the previous one
            if (pending)
            {
                pack_line(&job->buffer[(pending_row - (uint32_t)job->first_row) *
                                       (uint32_t)width], width);
                pending = false;
            }

            // Wait for the line to end
            status = wait_href(false, armed, NULL);

            if (armed && (status == HM01B0_OK))
            {
                // Number of samples this line produced
                samples = dma_stop();
                // Record the first line's length and edge count
                if (info->line_cycles == 0U)
                {
                    info->line_cycles = cycle_count() - start;
                    info->pclk_edges  = samples;
                }
                // Track the shortest and longest lines
                if ((samples / 2U) < (uint32_t)info->min_pixels)
                {
                    info->min_pixels = (uint16_t)(samples / 2U);
                }
                if ((samples / 2U) > (uint32_t)info->max_pixels)
                {
                    info->max_pixels = (uint16_t)(samples / 2U);
                }

                if (samples != expected)
                {
                    bad_line = true;         // finish the frame, then report
                }
                else if (job->buffer != NULL)
                {
                    // Good line: pack it during the next line
                    pending     = true;
                    pending_row = row;
                }
                else
                {
                    // measuring only
                }
            }
            // Move on to the next row
            info->lines_per_frame++;
            row++;
            if ((!job->full_frame) && (row >= last_row))
            {
                done = true;                     // got every row we wanted
            }
        }
    }

    // Pack the last captured line
    if ((status == HM01B0_OK) && pending)
    {
        pack_line(&job->buffer[(pending_row - (uint32_t)job->first_row) *
                               (uint32_t)width], width);
    }

    // Only turn interrupts back on if they were on before
    if (!ints_were_off)
    {
        IntMasterEnable();
    }

    // No line was sampled
    if (info->min_pixels == 0xFFFFU)
    {
        info->min_pixels = 0U;
    }
    if ((status == HM01B0_OK) && (row < last_row))
    {
        status = HM01B0_ERR_TIMEOUT;             // frame ended too early
    }
    // A line had the wrong number of samples
    if ((status == HM01B0_OK) && bad_line)
    {
        status = HM01B0_ERR_DATA;
    }
    return status;
}

/** Run every pass of @p job, repeating a pass that saw a bad line. */
static hm01b0_status_t capture_job(const capture_job_t *job,
                                   hm01b0_frame_info_t *info)
{
    hm01b0_status_t status = HM01B0_OK;
    const uint16_t passes = (job->row_count > 1U) ? 2U : 1U;
    uint16_t pass;
    uint32_t attempt;

    // Pass 0 takes even rows, pass 1 odd rows
    for (pass = 0U; (pass < passes) && (status == HM01B0_OK); pass++)
    {
        // Repeat a pass that saw a bad line, up to HM01B0_MAX_ATTEMPTS times
        attempt = 0U;
        do
        {
            status = capture_frame(job, pass, info);
            attempt++;
        } while ((status == HM01B0_ERR_DATA) &&
                 (attempt < HM01B0_MAX_ATTEMPTS));
    }
    return status;
}

/* ========================================================================== */
/* 5. Public API                                                              */
/* ========================================================================== */

hm01b0_status_t hm01b0_read_model_id(uint16_t *id)
{
    hm01b0_status_t status;
    uint8_t high = 0U;
    uint8_t low  = 0U;

    if (id == NULL)
    {
        status = HM01B0_ERR_PARAM;
    }
    else
    {
        // High byte, then low byte
        status = hm01b0_read_reg(HM01B0_REG_MODEL_ID_H, &high);
        if (status == HM01B0_OK)
        {
            status = hm01b0_read_reg(HM01B0_REG_MODEL_ID_L, &low);
        }
        // Join them into the 16-bit ID
        if (status == HM01B0_OK)
        {
            *id = (uint16_t)(((uint16_t)high << 8U) | (uint16_t)low);
        }
    }
    return status;
}

hm01b0_status_t hm01b0_init(const hm01b0_config_t *config)
{
    hm01b0_status_t status = HM01B0_OK;
    uint16_t id = 0U;
    uint32_t i;

    if (config == NULL)
    {
        status = HM01B0_ERR_PARAM;
    }
    else
    {
        // Save the settings; not ready until everything below works
        s_initialised = false;
        s_config = *config;

        // Set up the hardware: I2C, pixel pins, timer, DMA
        i2c_setup();
        pixel_bus_setup();
        cycle_timer_setup();
        dma_trigger_setup();
        s_bus_ready = true;

        // Check that the sensor answers before doing anything else
        status = hm01b0_read_model_id(&id);
        if ((status == HM01B0_OK) && (id != HM01B0_MODEL_ID))
        {
            status = HM01B0_ERR_ID;
        }

        // Soft reset (value as used by Arducam/PicoHM01B0 for this module)
        if (status == HM01B0_OK)
        {
            status = hm01b0_write_reg(HM01B0_REG_SW_RESET, 0x00U);
            bsp_delay_ms(HM01B0_RESET_DELAY_MS);
        }

        // Load the register table
        for (i = 0U; (i < HM01B0_INIT_REG_COUNT) && (status == HM01B0_OK); i++)
        {
            status = hm01b0_write_reg(s_init_regs[i].reg, s_init_regs[i].value);
        }

        // Resolution, timing and orientation
        if (status == HM01B0_OK)
        {
            status = apply_resolution(&s_config);
        }
        // Start streaming
        if (status == HM01B0_OK)
        {
            status = hm01b0_write_reg(HM01B0_REG_MODE_SELECT, 0x01U);
        }
        // Ready for captures
        if (status == HM01B0_OK)
        {
            s_initialised = true;
        }
    }
    return status;
}

hm01b0_status_t hm01b0_set_test_pattern(hm01b0_test_pattern_t pattern)
{
    // Select the pattern
    hm01b0_status_t status = hm01b0_write_reg(HM01B0_REG_TEST_PATTERN_MODE,
                                              (uint8_t)pattern);
    if (status == HM01B0_OK)
    {
        // Apply it
        status = hm01b0_write_reg(HM01B0_REG_GRP_PARAM_HOLD, 0x01U);
    }
    return status;
}

uint16_t hm01b0_width(void)
{
    return (s_config.resolution == HM01B0_RES_164X122) ?
           (uint16_t)HM01B0_BINNED_WIDTH : (uint16_t)HM01B0_FULL_WIDTH;
}

uint16_t hm01b0_height(void)
{
    return (s_config.resolution == HM01B0_RES_164X122) ?
           (uint16_t)HM01B0_BINNED_HEIGHT : (uint16_t)HM01B0_FULL_HEIGHT;
}

hm01b0_status_t hm01b0_measure(hm01b0_frame_info_t *info)
{
    hm01b0_status_t status = HM01B0_ERR_NOT_INIT;
    capture_job_t job = { 0U, 0U, NULL, true };

    if (info == NULL)
    {
        status = HM01B0_ERR_PARAM;
    }
    else if (s_initialised)
    {
        // Count every row of one frame
        job.row_count = hm01b0_height();
        status = capture_frame(&job, 0U, info);   // one frame, no storage
    }
    else
    {
        // not initialised
    }
    return status;
}

hm01b0_status_t hm01b0_capture_rows(uint16_t first_row, uint16_t row_count,
                                    uint8_t *buffer, uint32_t buffer_size)
{
    hm01b0_status_t status = HM01B0_ERR_NOT_INIT;
    hm01b0_frame_info_t info;
    capture_job_t job = { 0U, 0U, NULL, false };

    if ((buffer == NULL) || (row_count == 0U) ||
        (((uint32_t)first_row + (uint32_t)row_count) > (uint32_t)hm01b0_height()))
    {
        status = HM01B0_ERR_PARAM;
    }
    else if (buffer_size < ((uint32_t)row_count * (uint32_t)hm01b0_width()))
    {
        status = HM01B0_ERR_BUFFER;
    }
    else if (s_initialised)
    {
        // Capture the rows into the caller's buffer (two passes)
        job.first_row = first_row;
        job.row_count = row_count;
        job.buffer    = buffer;
        status = capture_job(&job, &info);
    }
    else
    {
        // not initialised
    }
    return status;
}

hm01b0_status_t hm01b0_capture_lines(uint8_t *line_buffer,
                                     uint32_t line_buffer_size,
                                     hm01b0_line_cb_t callback,
                                     void *context)
{
    hm01b0_status_t status = HM01B0_ERR_NOT_INIT;
    const uint16_t height = hm01b0_height();
    const uint16_t width  = hm01b0_width();
    uint16_t row;

    if ((line_buffer == NULL) || (callback == NULL))
    {
        status = HM01B0_ERR_PARAM;
    }
    else if (line_buffer_size < (uint32_t)width)
    {
        status = HM01B0_ERR_BUFFER;
    }
    else if (s_initialised)
    {
        // One row per frame: the callback runs with interrupts on and may
        // take as long as it needs (the next row comes from a later frame)
        status = HM01B0_OK;
        for (row = 0U; (row < height) && (status == HM01B0_OK); row++)
        {
            // Capture one row
            status = hm01b0_capture_rows(row, 1U, line_buffer, line_buffer_size);
            // Hand it over; the callback can stop the capture
            if ((status == HM01B0_OK) &&
                (!callback(row, line_buffer, width, context)))
            {
                status = HM01B0_ERR_CALLBACK;
            }
        }
    }
    else
    {
        // not initialised
    }
    return status;
}
