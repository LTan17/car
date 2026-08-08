#!/usr/bin/env python3
import time
import spidev

SPI_BUS = 0
SPI_CS = 0
SPI_SPEED_HZ = 500_000

spi = spidev.SpiDev()
spi.open(SPI_BUS, SPI_CS)
spi.mode = 0
spi.max_speed_hz = SPI_SPEED_HZ
spi.bits_per_word = 8

pattern = [0xAA, 0x55]

print("Sending 0xAA 0x55 continuously on /dev/spidev0.0")
print("Measure: pin 23=SCK, pin 19=MOSI, pin 24=CS0, any GND pin")
print("Press Ctrl+C to stop.")

try:
    while True:
        spi.xfer2(pattern)
        time.sleep(0.001)
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    spi.close()
