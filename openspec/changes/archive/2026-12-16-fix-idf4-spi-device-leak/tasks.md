## 1. Fix

- [x] 1.1 Add the private member `m_ethSpiDev` (guarded for IDF < 5.0) to `EthWiFiManager.h`.
- [x] 1.2 In the IDF 4.x branches for DM9051, KSZ8851SNL and W5500 in `initEthernet()`, store the handle and check the result of `spi_bus_add_device()` (fail through `fail()`).
- [x] 1.3 In `teardownEthernet()`, remove the device after the MAC is deleted, unless the KSZ8851SNL driver already removed it or the driver uninstall failed. Do it before `spi_bus_free()`.

## 2. Release

- [x] 2.1 Bump the version to 0.4.1 in `library.json` and `library.properties`, and add a "Changes in 0.4.1" entry to the README.

## 3. Verification

- [x] 3.1 Build the IDF 4.4 envs (`esp32s3_w5500`, `esp32_dm9051`, `esp32_ksz8851snl`) and the IDF 5.5 envs (`esp32s3_eth_dhcp_server`, `hwtest_init_failure_cleanup`).
- [x] 3.2 Hardware check on IDF 4.4 (optional, maintainer): `hwtest_init_failure_cleanup` built on the stock platform shows the bus freed after every failed attempt. (Not done: skipped by maintainer decision; the IDF 4.4 path is build-verified only.)

## 4. Internal EMAC check on WT32-ETH02 (maintainer)

- [x] 4.1 Add `-DETHDHCP_INTERNAL_EMAC` support to the `EthDhcpServer` example, plus the envs `esp32_eth_dhcp_server_internal_emac` and `esp32_internal_emac_idf5` (pioarduino). Let `InternalEmac` take its WiFi credentials from build flags.
- [x] 4.2 On the WT32-ETH02: the DHCP server leases server + 1 to a directly connected PC and the peer answers ping, with WiFi active at the same time.
- [x] 4.3 On the WT32-ETH02: cable unplug switches to WiFi and re-plug returns to Ethernet, on both `esp32_internal_emac` (IDF 4.4) and `esp32_internal_emac_idf5`.
