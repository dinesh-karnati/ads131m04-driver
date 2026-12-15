# ADS131M04 portable C driver

A small, hardware-agnostic C99 driver for the **TI ADS131M04**, a 4-channel, 24-bit, simultaneous-sampling delta-sigma ADC used in biomedical, power-metering and sensor front ends. Everything above the SPI bus is portable: one transfer callback is all the driver needs, so it runs on Zephyr, FreeRTOS, bare-metal STM32/nRF52, or host-side unit tests.

## Features

- Frame-based SPI protocol: 6 × 24-bit words (response, CH0–CH3, CRC)
- Commands: `RESET` (with `0xFF24` acknowledge check), `NULL`, `RREG`, `WREG` (with write-acknowledge check)
- Output CRC verification (CRC-16-CCITT, `0x1021`, seed `0xFFFF`); corrupted frames are rejected
- Device ID check (channel count from `ID[11:8]`)
- Per-channel PGA gain (1–128) via read-modify-write of `GAIN1`
- 24-bit sign extension and code-to-microvolt scaling with 64-bit math (no float required)
- Compiles warning-free with `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`

## Using it

```c
#include "ads131m04.h"

static int spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    /* assert CS, full-duplex transfer of len bytes, release CS; return 0 on success */
    return board_spi_transfer(ctx, tx, rx, len);
}

ads131m04_t adc;
ads131m04_init(&adc, spi_xfer, &spi_bus);
ads131m04_reset(&adc);
ads131m04_check_id(&adc);
ads131m04_set_gain(&adc, 0, ADS131M04_GAIN_8);

/* on each DRDY interrupt */
ads131m04_frame_t f;
if (ads131m04_read_frame(&adc, &f) == ADS131M04_OK) {
    int32_t ch0_uv = ads131m04_code_to_uv(f.raw[0], ADS131M04_GAIN_8);
}
```

On Zephyr, wrap `spi_transceive_dt()` in the callback. On STM32 HAL, wrap `HAL_SPI_TransmitReceive()`.

## Build and test (host)

```sh
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure
```

The tests use a scripted SPI mock that records every frame the driver sends and replays device responses. They cover command encoding, the CRC known-answer vector, sign extension and scaling at the extremes, reset/write acknowledgements, gain read-modify-write, CRC-error rejection and SPI-error propagation. GitHub Actions runs them on every push.

## Assumptions

Device defaults after reset: 24-bit words, input CRC off, output CRC on (CCITT). Other word lengths are not handled yet.

## License

MIT
