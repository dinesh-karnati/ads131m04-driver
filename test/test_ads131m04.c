/**
 * Host-side unit tests for the ADS131M04 driver, using a scripted SPI mock.
 * Build and run: cmake -B build && cmake --build build && ctest --test-dir build
 */
#include "ads131m04.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;
static int checks = 0;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* ---------- scripted SPI mock ---------- */
#define MAX_FRAMES 8
typedef struct {
    uint8_t rx[MAX_FRAMES][ADS131M04_FRAME_BYTES]; /* what the "device" returns */
    uint8_t tx[MAX_FRAMES][ADS131M04_FRAME_BYTES]; /* what the driver sent */
    int count;
    int fail_at;
} mock_t;

static int mock_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    mock_t *m = (mock_t *)ctx;
    if (len != ADS131M04_FRAME_BYTES || m->count >= MAX_FRAMES || m->count == m->fail_at) {
        return -1;
    }
    memcpy(m->tx[m->count], tx, len);
    memcpy(rx, m->rx[m->count], len);
    m->count++;
    return 0;
}

static void mock_reset(mock_t *m)
{
    memset(m, 0, sizeof(*m));
    m->fail_at = -1;
}

static void set_word16(uint8_t *frame, int word, uint16_t v)
{
    frame[word * 3] = (uint8_t)(v >> 8);
    frame[word * 3 + 1] = (uint8_t)v;
    frame[word * 3 + 2] = 0;
}

static void set_word24(uint8_t *frame, int word, uint32_t v)
{
    frame[word * 3] = (uint8_t)(v >> 16);
    frame[word * 3 + 1] = (uint8_t)(v >> 8);
    frame[word * 3 + 2] = (uint8_t)v;
}

static uint16_t sent_cmd(const mock_t *m, int frame)
{
    return (uint16_t)((m->tx[frame][0] << 8) | m->tx[frame][1]);
}

/* ---------- tests ---------- */

static void test_crc_known_vector(void)
{
    /* CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1 */
    const uint8_t msg[] = "123456789";
    CHECK(ads131m04_crc16(msg, 9) == 0x29B1);
}

static void test_command_encoding(void)
{
    CHECK(ads131m04_cmd_rreg(ADS131M04_REG_ID, 1) == 0xA000);
    CHECK(ads131m04_cmd_rreg(ADS131M04_REG_GAIN1, 1) == 0xA200);
    CHECK(ads131m04_cmd_wreg(ADS131M04_REG_GAIN1, 1) == 0x6200);
    CHECK(ads131m04_cmd_wreg(ADS131M04_REG_MODE, 2) == 0x6101);
}

static void test_sign_extend_and_scaling(void)
{
    CHECK(ads131m04_sign_extend24(0x7FFFFF) == 8388607);
    CHECK(ads131m04_sign_extend24(0x800000) == -8388608);
    CHECK(ads131m04_sign_extend24(0xFFFFFF) == -1);
    /* full-scale positive at gain 1 is just under +1.2 V */
    CHECK(ads131m04_code_to_uv(8388607, ADS131M04_GAIN_1) == 1199999);
    CHECK(ads131m04_code_to_uv(-8388608, ADS131M04_GAIN_1) == -1200000);
    /* gain 8 divides the range by 8 */
    CHECK(ads131m04_code_to_uv(-8388608, ADS131M04_GAIN_8) == -150000);
}

static void test_reset_ack(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    set_word16(m.rx[1], 0, ADS131M04_RESET_ACK);
    CHECK(ads131m04_reset(&dev) == ADS131M04_OK);
    CHECK(sent_cmd(&m, 0) == ADS131M04_CMD_RESET);
    CHECK(sent_cmd(&m, 1) == ADS131M04_CMD_NULL);

    mock_reset(&m);
    set_word16(m.rx[1], 0, 0x0000); /* wrong ack */
    CHECK(ads131m04_reset(&dev) == ADS131M04_ERR_ACK);
}

static void test_read_reg_and_id(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    set_word16(m.rx[1], 0, 0x2400); /* ID: 4 channels */
    CHECK(ads131m04_check_id(&dev) == ADS131M04_OK);
    CHECK(sent_cmd(&m, 0) == 0xA000);

    mock_reset(&m);
    set_word16(m.rx[1], 0, 0x2200); /* a 2-channel part */
    CHECK(ads131m04_check_id(&dev) == ADS131M04_ERR_ID);
}

static void test_write_reg_ack_and_payload(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    set_word16(m.rx[1], 0, (uint16_t)(0x4000 | (ADS131M04_REG_MODE << 7)));
    CHECK(ads131m04_write_reg(&dev, ADS131M04_REG_MODE, 0x0510) == ADS131M04_OK);
    CHECK(sent_cmd(&m, 0) == ads131m04_cmd_wreg(ADS131M04_REG_MODE, 1));
    CHECK(m.tx[0][3] == 0x05 && m.tx[0][4] == 0x10 && m.tx[0][5] == 0x00);

    mock_reset(&m);
    set_word16(m.rx[1], 0, 0x0000);
    CHECK(ads131m04_write_reg(&dev, ADS131M04_REG_MODE, 0x0510) == ADS131M04_ERR_ACK);
}

static void test_set_gain_read_modify_write(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    set_word16(m.rx[1], 0, 0x0001);                                       /* current GAIN1: CH0 = x2 */
    set_word16(m.rx[3], 0, (uint16_t)(0x4000 | (ADS131M04_REG_GAIN1 << 7))); /* WREG ack */
    CHECK(ads131m04_set_gain(&dev, 2, ADS131M04_GAIN_32) == ADS131M04_OK);
    /* CH2 field (bits 10:8) = 5, CH0 field preserved */
    CHECK(m.tx[2][3] == 0x05 && m.tx[2][4] == 0x01);
    CHECK(dev.gain[2] == ADS131M04_GAIN_32);
    CHECK(ads131m04_set_gain(&dev, 4, ADS131M04_GAIN_1) == ADS131M04_ERR_ARG);
}

static void test_read_frame_crc(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    set_word16(m.rx[0], 0, 0x050F);       /* status: DRDY bits set */
    set_word24(m.rx[0], 1, 0x000100);     /* +256 */
    set_word24(m.rx[0], 2, 0xFFFF00);     /* -256 */
    set_word24(m.rx[0], 3, 0x7FFFFF);
    set_word24(m.rx[0], 4, 0x800000);
    uint16_t crc = ads131m04_crc16(m.rx[0], 15);
    set_word16(m.rx[0], 5, crc);
    memcpy(m.rx[1], m.rx[0], ADS131M04_FRAME_BYTES);
    m.rx[1][4] ^= 0x01;                   /* corrupt one bit in CH0 */

    ads131m04_frame_t f;
    CHECK(ads131m04_read_frame(&dev, &f) == ADS131M04_OK);
    CHECK(f.status == 0x050F);
    CHECK(f.raw[0] == 256 && f.raw[1] == -256);
    CHECK(f.raw[2] == 8388607 && f.raw[3] == -8388608);
    CHECK(ads131m04_read_frame(&dev, &f) == ADS131M04_ERR_CRC);
}

static void test_spi_error_propagates(void)
{
    mock_t m; ads131m04_t dev; mock_reset(&m);
    ads131m04_init(&dev, mock_xfer, &m);
    m.fail_at = 1;
    uint16_t v;
    CHECK(ads131m04_read_reg(&dev, ADS131M04_REG_STATUS, &v) == ADS131M04_ERR_SPI);
    CHECK(ads131m04_init(NULL, mock_xfer, &m) == ADS131M04_ERR_ARG);
}

int main(void)
{
    test_crc_known_vector();
    test_command_encoding();
    test_sign_extend_and_scaling();
    test_reset_ack();
    test_read_reg_and_id();
    test_write_reg_ack_and_payload();
    test_set_gain_read_modify_write();
    test_read_frame_crc();
    test_spi_error_propagates();
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
