## Why

On ESP-IDF 4.x (Arduino-ESP32 2.x) the library attaches the SPI device for W5500, DM9051 and KSZ8851SNL itself, but it discards the handle. The W5500 and DM9051 MAC drivers of IDF 4.4 do not remove that device when they are deleted (the KSZ8851SNL driver does). A failed Ethernet initialisation therefore leaves the device attached: `spi_bus_free()` then fails, and the bus stays initialised. Every retry attaches one more device until the bus runs out of chip-select slots. This breaks the 0.4.0 requirement "Failed Ethernet initialisation leaves no residue" on IDF 4.x. The bug was found in a review after 0.4.0, and its hardware test ran on IDF 5.5 only.

## What Changes

- On IDF 4.x the library keeps the SPI device handle it attaches, and it checks the result of `spi_bus_add_device()`.
- During teardown, after the MAC is deleted, the library removes that device unless the MAC driver already removed it (KSZ8851SNL). This happens before the SPI bus is freed. The device is also removed when the MAC object was never created.
- IDF 5.x is unchanged: there the drivers attach and remove the device themselves.
- Version 0.4.1.

## Capabilities

### New Capabilities

### Modified Capabilities
- `spi-ethernet-init`: "Failed Ethernet initialisation leaves no residue" now names the SPI device explicitly and applies to every supported ESP-IDF version and SPI module.

## Impact

- `src/EthWiFiManager.h`: a new private member, IDF 4.x only.
- `src/EthWiFiManager.cpp`: the IDF 4.x branches of `initEthernet()`, and `teardownEthernet()`.
- `library.json`, `library.properties`, `README.md` (changelog).
- No API change. Internal EMAC is not affected.
