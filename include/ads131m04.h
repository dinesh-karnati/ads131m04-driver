/**
 * @file ads131m04.h
 * @brief Portable driver for the TI ADS131M04 4-channel, 24-bit simultaneous-sampling ADC.
 *
 * The driver is hardware-agnostic: the application supplies one SPI full-duplex
 * transfer callback. It works the same on Zephyr, FreeRTOS, bare-metal STM32/nRF
 * or a host-side unit test.
 *
 * Assumptions (device defaults after reset):
 *   - 24-bit word length (MODE.WLENGTH = 01b)
 *   - input CRC disabled, output CRC enabled (CCITT, MODE.CRC_TYPE = 0)
 *   - one frame = 6 words: response/status, CH0..CH3, CRC
 */
#ifndef ADS131M04_H
#define ADS131M04_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADS131M04_NUM_CHANNELS   4U
#define ADS131M04_WORD_BYTES     3U
#define ADS131M04_FRAME_WORDS    (ADS131M04_NUM_CHANNELS + 2U)
#define ADS131M04_FRAME_BYTES    (ADS131M04_FRAME_WORDS * ADS131M04_WORD_BYTES)

/* Register map (datasheet section 8.6) */
#define ADS131M04_REG_ID         0x00U
#define ADS131M04_REG_STATUS     0x01U
#define ADS131M04_REG_MODE       0x02U
#define ADS131M04_REG_CLOCK      0x03U
#define ADS131M04_REG_GAIN1      0x04U
#define ADS131M04_REG_CFG        0x06U

/* Commands (16-bit, sent MSB-aligned in the first word of a frame) */
#define ADS131M04_CMD_NULL       0x0000U
#define ADS131M04_CMD_RESET      0x0011U
#define ADS131M04_CMD_STANDBY    0x0022U
#define ADS131M04_CMD_WAKEUP     0x0033U
#define ADS131M04_CMD_LOCK       0x0555U
#define ADS131M04_CMD_UNLOCK     0x0655U

/* Expected response to RESET for a 4-channel device */
#define ADS131M04_RESET_ACK      0xFF24U

/* Internal reference voltage, in microvolts */
#define ADS131M04_VREF_UV        1200000L

typedef enum {
    ADS131M04_OK = 0,
    ADS131M04_ERR_ARG,
    ADS131M04_ERR_SPI,
    ADS131M04_ERR_CRC,
    ADS131M04_ERR_ACK,
    ADS131M04_ERR_ID
} ads131m04_status_t;

/** PGA gain codes for the GAIN1 register (gain = 2^code). */
typedef enum {
    ADS131M04_GAIN_1 = 0,
    ADS131M04_GAIN_2,
    ADS131M04_GAIN_4,
    ADS131M04_GAIN_8,
    ADS131M04_GAIN_16,
    ADS131M04_GAIN_32,
    ADS131M04_GAIN_64,
    ADS131M04_GAIN_128
} ads131m04_gain_t;

/**
 * Full-duplex SPI transfer. Must assert CS for the whole transfer.
 * @return 0 on success, non-zero on bus error.
 */
typedef int (*ads131m04_spi_xfer_t)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len);

typedef struct {
    ads131m04_spi_xfer_t xfer;
    void *ctx;
    bool check_crc;                           /**< verify output CRC on data frames */
    uint8_t gain[ADS131M04_NUM_CHANNELS];     /**< cached gain codes, used for scaling */
} ads131m04_t;

typedef struct {
    uint16_t status;                          /**< response / STATUS word (upper 16 bits) */
    int32_t  raw[ADS131M04_NUM_CHANNELS];     /**< sign-extended 24-bit conversion codes */
} ads131m04_frame_t;

/* --- pure helpers (no I/O) --- */
uint16_t ads131m04_crc16(const uint8_t *data, size_t len);
uint16_t ads131m04_cmd_rreg(uint8_t addr, uint8_t count);
uint16_t ads131m04_cmd_wreg(uint8_t addr, uint8_t count);
int32_t  ads131m04_sign_extend24(uint32_t word);
int32_t  ads131m04_code_to_uv(int32_t code, ads131m04_gain_t gain);

/* --- device API --- */
ads131m04_status_t ads131m04_init(ads131m04_t *dev, ads131m04_spi_xfer_t xfer, void *ctx);
ads131m04_status_t ads131m04_reset(ads131m04_t *dev);
ads131m04_status_t ads131m04_read_reg(ads131m04_t *dev, uint8_t addr, uint16_t *value);
ads131m04_status_t ads131m04_write_reg(ads131m04_t *dev, uint8_t addr, uint16_t value);
ads131m04_status_t ads131m04_check_id(ads131m04_t *dev);
ads131m04_status_t ads131m04_set_gain(ads131m04_t *dev, uint8_t channel, ads131m04_gain_t gain);
ads131m04_status_t ads131m04_read_frame(ads131m04_t *dev, ads131m04_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* ADS131M04_H */
