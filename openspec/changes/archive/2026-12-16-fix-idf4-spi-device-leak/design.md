## Context

On ESP-IDF 4.x, `initEthernet()` calls `spi_bus_add_device()` itself and passes the handle to `ETH_<CHIP>_DEFAULT_CONFIG(handle)`. On IDF 5.x the MAC driver attaches the device from `spi_host` plus `spi_devcfg` and removes it in `del()`.

We read the IDF v4.4.7 sources: `emac_ksz8851_del()` calls `spi_bus_remove_device()`, while `emac_w5500_del()` and `emac_dm9051_del()` do not.

## Goals / Non-Goals

**Goals:**
- After any teardown on IDF 4.x, the SPI device is detached exactly once.
- The bus can then be freed.

**Non-Goals:**
- Changing IDF 5.x behaviour.
- Making `disableEthernet()` tear down the driver. It only stops it, as before.

## Decisions

### D1: Keep the handle in a member, guarded for IDF < 5.0
`spi_device_handle_t m_ethSpiDev` exists only when `ESP_IDF_VERSION < 5.0.0`, so IDF 5.x builds are untouched. The three IDF 4.x branches check the result of `spi_bus_add_device()`: on error they log and go through `fail()`.

### D2: Ownership hand-over follows the driver
- **KSZ8851SNL:** after `m_ethMac->del()` succeeds, the device has been removed by the driver, so the library forgets the handle.
- **W5500 and DM9051, or a MAC that was never created:** the library removes the device itself.

If `esp_eth_driver_uninstall()` fails, the MAC still references the device. The library then leaks the handle on purpose instead of removing a device that is in use, which matches how the MAC/PHY objects are handled in that path. The device is removed before `spi_bus_free()`.

## Risks / Trade-offs

- A later IDF 4.x release could change the W5500/DM9051 `del()` to remove the device itself, which would make the library remove it twice. This risk is accepted: IDF 4.4 is the last 4.x line and these drivers are frozen.
