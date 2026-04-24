/* imu_test.c
 *
 * Smart Lock System — MMA8451Q Accelerometer (IMU) hardware functional test
 *
 * =====================================================================
 *  Project build
 * =====================================================================
 *  This test uses the MCUXpresso SDK path:
 *
 *    1. MCUXpresso IDE → File → New → Import SDK Examples
 *    2. Select frdmkl46z (make sure you pick the right board), click Next
 *    3. Expand driver_examples → i2c → check i2c_read_accel_value_transfer → Finish
 *    4. The imported project ships with fsl_i2c / board.c / pin_mux.c and other SDK files
 *    5. Delete the original main.c content entirely and paste this imu_test.c in its place
 *    6. Build & Flash
 *
 *  IMPORTANT: do not use the course-provided 3140_i2c.c library — it is
 *  written for the MK64F12, and PORT_PCR_ODE_MASK does not exist in the
 *  KL46Z SDK, so it fails to compile immediately. On KL46Z, muxing a pin
 *  as SCL/SDA automatically selects open-drain; no manual setting needed.
 *
 * =====================================================================
 *  Hardware (on-board MMA8451Q, no external wiring required)
 * =====================================================================
 *  MMA8451Q signal ─── KL46Z pin (hard-wired on the PCB)
 *    SCL           ─── PTE24 (I2C0_SCL)
 *    SDA           ─── PTE25 (I2C0_SDA)
 *    INT1          ─── PTC5  (GPIO, optional for motion/free-fall interrupt)
 *    INT2          ─── PTD1  (GPIO, optional)
 *
 *  I2C address: 0x1D (7-bit)
 *  WHO_AM_I expected value: 0x1A
 *
 * =====================================================================
 *  Test content
 * =====================================================================
 *  Phase 1: Read WHO_AM_I (0x0D) → expect 0x1A, confirms I2C link is up
 *  Phase 2: Software reset, then configure 2g range, 100Hz sample rate, Active Mode
 *  Phase 3: Continuously read the X/Y/Z 14-bit acceleration values, print every 100ms
 *  Phase 4: Shake detection (delta exceeds threshold → print [SHAKE] message)
 *
 * =====================================================================
 *  Integration TODOs
 * =====================================================================
 *  1. PIT 100Hz sampling + FFT spectral analysis is not done yet (that belongs
 *     to the "vibration-detection stream" Task 2 of the Smart Lock plan,
 *     to be done at integration time).
 *  2. INT1/INT2 interrupt-driven mode is not wired (this version uses polling;
 *     at integration it will switch to the ISR-only-flag pattern, matching
 *     the reed switch / MFRC522 IRQ architecture).
 *  3. If init_i2c / init_mma8451 internally call BOARD_InitPins/BootClockRUN,
 *     these must be pulled out at integration so that main() calls them once
 *     centrally (same pattern as LCD / MFRC522).
 */

#include <stdint.h>
#include "fsl_i2c.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "pin_mux.h"
#include "clock_config.h"

// ---------- MMA8451Q I2C address ----------
#define MMA_I2C_ADDR         0x1D

// ---------- MMA8451Q register addresses ----------
#define MMA_STATUS           0x00
#define MMA_OUT_X_MSB        0x01
#define MMA_WHO_AM_I         0x0D    // Expected: 0x1A
#define MMA_XYZ_DATA_CFG     0x0E    // ±2g/4g/8g range selection
#define MMA_CTRL_REG1        0x2A    // ODR + Active Mode
#define MMA_CTRL_REG2        0x2B    // Software reset

// ---------- I2C config ----------
#define MMA_I2C              I2C0
#define MMA_I2C_BAUDRATE     100000U
#define MMA_I2C_CLK_FREQ     CLOCK_GetFreq(I2C0_CLK_SRC)

// ---------- Shake-detection threshold (delta over this value is a "shake") ----------
#define SHAKE_THRESHOLD      1000   // Uncalibrated units; tune after real measurement

// =====================================================================
//  I2C Read / Write helpers
// =====================================================================
static status_t mma_write_reg(uint8_t reg, uint8_t val)
{
    i2c_master_transfer_t xfer = { 0 };
    xfer.slaveAddress   = MMA_I2C_ADDR;
    xfer.direction      = kI2C_Write;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = &val;
    xfer.dataSize       = 1;
    return I2C_MasterTransferBlocking(MMA_I2C, &xfer);
}

static status_t mma_read_reg(uint8_t reg, uint8_t *val)
{
    i2c_master_transfer_t xfer = { 0 };
    xfer.slaveAddress   = MMA_I2C_ADDR;
    xfer.direction      = kI2C_Read;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = val;
    xfer.dataSize       = 1;
    return I2C_MasterTransferBlocking(MMA_I2C, &xfer);
}

static status_t mma_read_xyz(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t buf[6] = { 0 };
    i2c_master_transfer_t xfer = { 0 };
    xfer.slaveAddress   = MMA_I2C_ADDR;
    xfer.direction      = kI2C_Read;
    xfer.subaddress     = MMA_OUT_X_MSB;
    xfer.subaddressSize = 1;
    xfer.data           = buf;
    xfer.dataSize       = 6;
    status_t s = I2C_MasterTransferBlocking(MMA_I2C, &xfer);
    if (s != kStatus_Success) return s;

    // 14-bit data: combine MSB + LSB, then arithmetic-shift right by 2
    // (LSB bits [1:0] are reserved)
    *x = (int16_t)((buf[0] << 8) | buf[1]) >> 2;
    *y = (int16_t)((buf[2] << 8) | buf[3]) >> 2;
    *z = (int16_t)((buf[4] << 8) | buf[5]) >> 2;
    return kStatus_Success;
}

// =====================================================================
//  MMA8451Q init: software reset → 2g range → 100Hz ODR → Active
// =====================================================================
static status_t mma_init(void)
{
    // 1. Verify comms
    PRINTF("  [CP5a] Before WHO_AM_I read\r\n");
    uint8_t who = 0;
    status_t s = mma_read_reg(MMA_WHO_AM_I, &who);
    PRINTF("  [CP5b] WHO_AM_I read returned status=%d, val=0x%02X\r\n",
           (int)s, who);
    if (s != kStatus_Success) {
        PRINTF("[FAIL] I2C transfer error (status=%d). Slave not ACKing.\r\n", (int)s);
        return kStatus_Fail;
    }
    if (who != 0x1A) {
        PRINTF("[FAIL] WHO_AM_I = 0x%02X (expect 0x1A)\r\n", who);
        return kStatus_Fail;
    }
    PRINTF("[PASS] WHO_AM_I = 0x1A, MMA8451Q alive.\r\n");

    // 2. Software reset (CTRL_REG2 bit 6)
    mma_write_reg(MMA_CTRL_REG2, 0x40);
    for (volatile uint32_t i = 0; i < 100000; i++) { }  // Wait for reset to complete

    // 3. Standby mode (CTRL_REG1 bit 0 = 0) — must be in standby before changing config
    mma_write_reg(MMA_CTRL_REG1, 0x00);

    // 4. Range: ±2g (XYZ_DATA_CFG bits[1:0] = 00)
    mma_write_reg(MMA_XYZ_DATA_CFG, 0x00);

    // 5. Enter Active Mode + 100Hz ODR
    //    CTRL_REG1: DR[2:0]=011 (100Hz), ACTIVE=1 → 0x19
    mma_write_reg(MMA_CTRL_REG1, 0x19);
    return kStatus_Success;
}

int main(void)
{
    BOARD_InitPins();
    BOARD_BootClockRUN();
    BOARD_InitDebugConsole();

    PRINTF("\r\n--- MMA8451Q IMU Test Start ---\r\n");
    PRINTF("[CP1] Boot OK\r\n");

    // ---------- Manually gate PORTE and mux PTE24/25 to I2C0 ----------
    //   BOARD_InitPins() may not configure these for us, as we learned with
    //   MFRC522. This is idempotent; setting it again does no harm.
    CLOCK_EnableClock(kCLOCK_PortE);
    PRINTF("[CP2] PortE clock enabled\r\n");

    PORTE->PCR[24] = PORT_PCR_MUX(5);   // PTE24 → I2C0_SCL (ALT5)
    PORTE->PCR[25] = PORT_PCR_MUX(5);   // PTE25 → I2C0_SDA (ALT5)
    PRINTF("[CP3] PTE24/25 muxed to I2C0 SCL/SDA\r\n");

    // ---------- Phase 1: I2C init ----------
    i2c_master_config_t cfg;
    I2C_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Bps = MMA_I2C_BAUDRATE;
    I2C_MasterInit(MMA_I2C, &cfg, MMA_I2C_CLK_FREQ);
    PRINTF("[CP4] I2C0 at %u Hz baud, clk_src=%u Hz\r\n",
           (unsigned)MMA_I2C_BAUDRATE, (unsigned)MMA_I2C_CLK_FREQ);

    // ---------- Phase 2: MMA8451Q init ----------
    PRINTF("[CP5] Calling mma_init()...\r\n");
    if (mma_init() != kStatus_Success) {
        PRINTF("[FAIL] MMA8451Q init failed. Check wiring.\r\n");
        while (1) { }
    }
    PRINTF("[CP6] MMA8451Q ready (2g, 100Hz, Active).\r\n");

    // ---------- Phase 3 & 4: continuous read + shake detection ----------
    int16_t x = 0, y = 0, z = 0;
    int16_t x_prev = 0, y_prev = 0, z_prev = 0;
    uint32_t sample_count = 0;

    while (1) {
        if (mma_read_xyz(&x, &y, &z) == kStatus_Success) {
            // Print every 10th sample (~1Hz) to avoid flooding the terminal
            if (++sample_count % 10 == 0) {
                PRINTF("[XYZ] X=%6d  Y=%6d  Z=%6d\r\n", x, y, z);
            }

            // Shake detection: per-axis delta over threshold
            int32_t dx = (x > x_prev) ? (x - x_prev) : (x_prev - x);
            int32_t dy = (y > y_prev) ? (y - y_prev) : (y_prev - y);
            int32_t dz = (z > z_prev) ? (z - z_prev) : (z_prev - z);
            if (dx > SHAKE_THRESHOLD || dy > SHAKE_THRESHOLD || dz > SHAKE_THRESHOLD) {
                PRINTF("[SHAKE] dx=%d dy=%d dz=%d\r\n",
                       (int)dx, (int)dy, (int)dz);
            }
            x_prev = x; y_prev = y; z_prev = z;
        }

        // ~100 Hz sampling (polling version; switch to PIT interrupt at integration)
        for (volatile uint32_t i = 0; i < 240000; i++) { }
    }
}
