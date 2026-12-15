/**
 * @file ads131m04.c
 * @brief Portable ADS131M04 driver implementation.
 */
#include "ads131m04.h"

#include <string.h>

/* ---------- pure helpers ---------- */

uint16_t ads131m04_crc16(const uint8_t *data, size_t len)
{
    /* CRC-16-CCITT, polynomial 0x1021, seed 0xFFFF (MODE.CRC_TYPE = 0) */
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t ads131m04_cmd_rreg(uint8_t addr, uint8_t count)
{
    /* 101a aaaa annn nnnn : n = count - 1 */
    return (uint16_t)(0xA000U | (((uint16_t)addr & 0x3FU) << 7) | (((uint16_t)count - 1U) & 0x7FU));
}

uint16_t ads131m04_cmd_wreg(uint8_t addr, uint8_t count)
{
    /* 011a aaaa annn nnnn : n = count - 1 */
    return (uint16_t)(0x6000U | (((uint16_t)addr & 0x3FU) << 7) | (((uint16_t)count - 1U) & 0x7FU));
}

int32_t ads131m04_sign_extend24(uint32_t word)
{
    word &= 0x00FFFFFFU;
    if ((word & 0x00800000U) != 0U) {
        return (int32_t)(word | 0xFF000000U);
    }
    return (int32_t)word;
}

int32_t ads131m04_code_to_uv(int32_t code, ads131m04_gain_t gain)
{
    /* LSB = VREF / (gain * 2^23); use 64-bit math to avoid overflow */
    const int64_t num = (int64_t)code * (int64_t)ADS131M04_VREF_UV;
    const int64_t den = (int64_t)(1L << (uint8_t)gain) * 8388608LL;
    return (int32_t)(num / den);
}

/* ---------- frame packing ---------- */

static void put_word16(uint8_t *dst, uint16_t value)
{
    /* 16-bit value MSB-aligned in a 24-bit word, LSB byte padded with zero */
    dst[0] = (uint8_t)(value >> 8);
    dst[1] = (uint8_t)(value & 0xFFU);
    dst[2] = 0U;
}

static uint32_t get_word24(const uint8_t *src)
{
    return ((uint32_t)src[0] << 16) | ((uint32_t)src[1] << 8) | (uint32_t)src[2];
}

static ads131m04_status_t transfer(ads131m04_t *dev, const uint8_t *tx, uint8_t *rx)
{
    if (dev->xfer(dev->ctx, tx, rx, ADS131M04_FRAME_BYTES) != 0) {
        return ADS131M04_ERR_SPI;
    }
    return ADS131M04_OK;
}

/* Send a command word (plus optional data words) and return the raw response frame. */
static ads131m04_status_t send_frame(ads131m04_t *dev, uint16_t cmd,
                                     const uint16_t *data, uint8_t ndata,
                                     uint8_t rx[ADS131M04_FRAME_BYTES])
{
    uint8_t tx[ADS131M04_FRAME_BYTES];
    (void)memset(tx, 0, sizeof(tx));
    put_word16(&tx[0], cmd);
    for (uint8_t i = 0U; (i < ndata) && (i < (ADS131M04_FRAME_WORDS - 1U)); i++) {
        put_word16(&tx[(size_t)(i + 1U) * ADS131M04_WORD_BYTES], data[i]);
    }
    return transfer(dev, tx, rx);
}

static uint16_t response_word(const uint8_t rx[ADS131M04_FRAME_BYTES])
{
    return (uint16_t)(get_word24(&rx[0]) >> 8);
}

/* ---------- device API ---------- */

ads131m04_status_t ads131m04_init(ads131m04_t *dev, ads131m04_spi_xfer_t xfer, void *ctx)
{
    if ((dev == NULL) || (xfer == NULL)) {
        return ADS131M04_ERR_ARG;
    }
    (void)memset(dev, 0, sizeof(*dev));
    dev->xfer = xfer;
    dev->ctx = ctx;
    dev->check_crc = true;
    return ADS131M04_OK;
}

ads131m04_status_t ads131m04_reset(ads131m04_t *dev)
{
    uint8_t rx[ADS131M04_FRAME_BYTES];
    ads131m04_status_t st = send_frame(dev, ADS131M04_CMD_RESET, NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    /* The acknowledgement arrives in the response word of the next frame. */
    st = send_frame(dev, ADS131M04_CMD_NULL, NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    if (response_word(rx) != ADS131M04_RESET_ACK) {
        return ADS131M04_ERR_ACK;
    }
    (void)memset(dev->gain, 0, sizeof(dev->gain));
    return ADS131M04_OK;
}

ads131m04_status_t ads131m04_read_reg(ads131m04_t *dev, uint8_t addr, uint16_t *value)
{
    uint8_t rx[ADS131M04_FRAME_BYTES];
    if ((dev == NULL) || (value == NULL) || (addr > 0x3FU)) {
        return ADS131M04_ERR_ARG;
    }
    ads131m04_status_t st = send_frame(dev, ads131m04_cmd_rreg(addr, 1U), NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    st = send_frame(dev, ADS131M04_CMD_NULL, NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    *value = response_word(rx);
    return ADS131M04_OK;
}

ads131m04_status_t ads131m04_write_reg(ads131m04_t *dev, uint8_t addr, uint16_t value)
{
    uint8_t rx[ADS131M04_FRAME_BYTES];
    if ((dev == NULL) || (addr > 0x3FU)) {
        return ADS131M04_ERR_ARG;
    }
    ads131m04_status_t st = send_frame(dev, ads131m04_cmd_wreg(addr, 1U), &value, 1U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    st = send_frame(dev, ADS131M04_CMD_NULL, NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    /* WREG acknowledge: 010a aaaa ammm mmmm, m = registers written - 1 */
    const uint16_t expected = (uint16_t)(0x4000U | ((uint16_t)addr << 7));
    if (response_word(rx) != expected) {
        return ADS131M04_ERR_ACK;
    }
    return ADS131M04_OK;
}

ads131m04_status_t ads131m04_check_id(ads131m04_t *dev)
{
    uint16_t id = 0U;
    ads131m04_status_t st = ads131m04_read_reg(dev, ADS131M04_REG_ID, &id);
    if (st != ADS131M04_OK) {
        return st;
    }
    /* ID[11:8] = channel count */
    if (((id >> 8) & 0x0FU) != ADS131M04_NUM_CHANNELS) {
        return ADS131M04_ERR_ID;
    }
    return ADS131M04_OK;
}

ads131m04_status_t ads131m04_set_gain(ads131m04_t *dev, uint8_t channel, ads131m04_gain_t gain)
{
    if ((dev == NULL) || (channel >= ADS131M04_NUM_CHANNELS) || ((uint8_t)gain > 7U)) {
        return ADS131M04_ERR_ARG;
    }
    uint16_t reg = 0U;
    ads131m04_status_t st = ads131m04_read_reg(dev, ADS131M04_REG_GAIN1, &reg);
    if (st != ADS131M04_OK) {
        return st;
    }
    const uint8_t shift = (uint8_t)(channel * 4U);
    reg = (uint16_t)((reg & (uint16_t)~(0x7U << shift)) | ((uint16_t)gain << shift));
    st = ads131m04_write_reg(dev, ADS131M04_REG_GAIN1, reg);
    if (st == ADS131M04_OK) {
        dev->gain[channel] = (uint8_t)gain;
    }
    return st;
}

ads131m04_status_t ads131m04_read_frame(ads131m04_t *dev, ads131m04_frame_t *frame)
{
    uint8_t rx[ADS131M04_FRAME_BYTES];
    if ((dev == NULL) || (frame == NULL)) {
        return ADS131M04_ERR_ARG;
    }
    ads131m04_status_t st = send_frame(dev, ADS131M04_CMD_NULL, NULL, 0U, rx);
    if (st != ADS131M04_OK) {
        return st;
    }
    if (dev->check_crc) {
        const size_t covered = (ADS131M04_FRAME_WORDS - 1U) * ADS131M04_WORD_BYTES;
        const uint16_t calc = ads131m04_crc16(rx, covered);
        const uint16_t recv = (uint16_t)(get_word24(&rx[covered]) >> 8);
        if (calc != recv) {
            return ADS131M04_ERR_CRC;
        }
    }
    frame->status = response_word(rx);
    for (uint8_t ch = 0U; ch < ADS131M04_NUM_CHANNELS; ch++) {
        frame->raw[ch] = ads131m04_sign_extend24(get_word24(&rx[(size_t)(ch + 1U) * ADS131M04_WORD_BYTES]));
    }
    return ADS131M04_OK;
}
