# STM32G474 Wi-Fi Programmable Firmware

Firmware for a NUCLEO-G474RE / STM32G474RE board. It is designed to work with
an ESP32-C6 Wi-Fi programmer.

Companion ESP32 firmware:
[ivixiz/espwifistmprogrammer](https://github.com/ivixiz/espwifistmprogrammer)

## What This Firmware Does

This is the STM32 application firmware. Besides the OLED and encoder demo UI,
it contains a small bootloader handoff hook:

* USART1 runs on `PA9` / `PA10` at `115200` baud with even parity.
* The ESP32 sends the magic bytes `ESPBOOT!`.
* The STM32 replies with `0xA5`.
* The STM32 stores a boot request in a backup register and performs a system
  reset.
* Very early after reset, the app sees that request and jumps to the STM32
  system ROM bootloader at `0x1FFF0000`.
* The ESP32 then programs flash through the official STM32 UART bootloader
  protocol.

The STM32 application itself does not write flash during Wi-Fi programming.
It only provides the controlled jump into the built-in ROM bootloader.

## Current Hardware Wiring

This is the wiring used during development with the Seeed Studio ESP32-C6 board
and NUCLEO-G474RE.

| ESP32-C6 board pin | ESP32 signal | NUCLEO-G474RE pin | STM32 signal | Purpose |
| --- | --- | --- | --- | --- |
| D6 / TX | GPIO16 / UART1 TX | D2 / PA10 | USART1_RX | ESP -> STM bootloader UART |
| D7 / RX | GPIO17 / UART1 RX | D6 / PA9 | USART1_TX | STM -> ESP bootloader UART |
| D1 | GPIO1 | NRST / RESET | NRST | Reset STM32 after flashing |
| D2 | GPIO2 | PB8 / BOOT0 | BOOT0 | Force user-flash boot after programming |
| GND | GND | GND | GND | Common ground |

Power note: when both boards are powered from USB, common GND is required, but
bridging `3V3` to `3V3` is usually not needed. Only connect the 3.3 V rails if
you intentionally power one board from the other and understand the power path
on both boards.

BOOT0 is on `PB8` in this setup. Keep `PB8` free for BOOT0.

## Application Pins

| Function | STM32 pin |
| --- | --- |
| ESP UART RX into STM32 | PA10 / USART1_RX |
| ESP UART TX from STM32 | PA9 / USART1_TX |
| ESP BOOT0 control | PB8 / BOOT0 |
| GC9D01 SPI1 SCK | PA5 |
| GC9D01 SPI1 MOSI | PA7 |
| GC9D01 CS | PA4 |
| GC9D01 DC | PB7 |
| GC9D01 RESET | NRST |
| GC9D01 backlight | PB6 (HIGH) |
| Encoder A | PC7 |
| Encoder B | PB3 |
| Encoder button | PB10 |

The GC9D01 module is the `160x40` variant and uses SPI1. The encoder A channel
uses `PC7`; this avoids the earlier PB4 routing issue and lets both encoder
directions work.

## Build

Regular release build:

```sh
cd /home/dima/Documents/VSCode/Rust/stmencoled
cargo build --release
```

To also regenerate the raw binary used by the ESP32 web uploader:

```sh
cd /home/dima/Documents/VSCode/Rust/stmencoled
cargo build-bin
```

`cargo build-bin` runs `cargo build --release` and then `arm-none-eabi-objcopy`
to update:

```text
target/thumbv7em-none-eabihf/release/stm32g474.bin
```

Use this `.bin` file on the ESP32 upload page.

## First Flash Through ST-Link

Wi-Fi programming needs this firmware to already be present on STM32, because
the ESP32 asks the running app to jump to the ROM bootloader. For the first
install, flash through ST-Link:

```sh
cd /home/dima/Documents/VSCode/Rust/stmencoled
cargo run --release
```

The runner in `.cargo/config.toml` uses `probe-rs` with chip
`STM32G474RETx`.

Alternatively, build the `.bin` and flash it with STM32CubeProgrammer:

```sh
cd /home/dima/Documents/VSCode/Rust/stmencoled
cargo build-bin
/home/dima/st/stm32cubeclt_1.19.0/STM32CubeProgrammer/bin/STM32_Programmer_CLI \
  -c port=SWD \
  -w target/thumbv7em-none-eabihf/release/stm32g474.bin 0x08000000 \
  -v \
  -rst
```

## Flash Updates Through ESP32-C6

1. Build the `.bin`:

   ```sh
   cd /home/dima/Documents/VSCode/Rust/stmencoled
   cargo build-bin
   ```

2. Make sure the ESP32-C6 firmware from
   [ivixiz/espwifistmprogrammer](https://github.com/ivixiz/espwifistmprogrammer)
   is running and connected to the same Wi-Fi router.
3. Open the ESP32 page from a phone or computer, for example:

   ```text
   http://192.168.0.68/
   ```

4. Upload:

   ```text
   target/thumbv7em-none-eabihf/release/stm32g474.bin
   ```

5. The ESP32 writes the binary to `0x08000000`, verifies it, pulls BOOT0 low,
   resets STM32 through NRST, and the new application starts.

## Notes

* Upload raw `.bin` files to the ESP32 page, not `.elf` and not `.hex`.
* If `cargo build --release` was run manually, the `.bin` may still be old.
  Use `cargo build-bin` before uploading through the browser.
* Future firmware versions should keep the `ESPBOOT!` USART1 hook if you want
  Wi-Fi programming to keep working.
* `PB8` must remain usable as BOOT0. If it is held high, STM32 will stay in the
  ROM bootloader instead of running the application.
