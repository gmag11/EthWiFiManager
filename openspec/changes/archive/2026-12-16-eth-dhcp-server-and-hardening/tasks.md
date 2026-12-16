# Tasks

Build verification is done by the maintainer in VSCode/PlatformIO. "Builds" below means all existing `platformio.ini` environments still compile, plus any new one. Hardware checks use the reference board (Waveshare ESP32-S3-ETH) and a PC on the other end of the cable.

## 1. Hardware reset pin (D1)

- [x] 1.1 Add `gpio_num_t resetPin = GPIO_NUM_NC` to `EthernetConfig`, with a doc comment. Verify that existing examples build unchanged.
- [x] 1.2 Implement the pre-probe reset in `begin()` and `enableEthernet()` (1 ms low, 10 ms settle; skipped when NC). Pass `resetPin` to `phyCfg.reset_gpio_num` in the SPI path. Verify with a logic probe or a log line that GPIO9 pulses once per start when it is set, and never when it is NC.
- [x] 1.3 Hardware check. With `resetPin = GPIO_NUM_9`, trigger `ESP.restart()` repeatedly (at least 10 times) while the cable is connected. Verify that the W5500 probe succeeds and the link comes up every time.

## 2. SPI bus ownership in the probe (D2)

- [x] 2.1 Track `ownsBus` in `probeSpiModule()` and free the bus only when it is owned, on every exit path. Verify by reading the code that every `spi_bus_free()` is guarded.
- [x] 2.2 Check: initialise `SPI2_HOST` in a test sketch before `begin()`, then call `spi_bus_add_device()` after `begin()` has probed. Verify that it succeeds, meaning the bus was not freed.

## 3. Teardown on failed Ethernet init (D5)

- [x] 3.1 Switch the ETH/IP handler registration in `initEthernet()` to `esp_event_handler_instance_register()` and store the instances. Verify that the existing examples still receive all events.
- [x] 3.2 Implement `teardownEthernet()`: stop the driver, delete the glue, uninstall the driver or delete the MAC/PHY, unregister the handlers, destroy the netif, free the owned bus, reset the members. Route every `return false` in `initEthernet()` through it. Verify by reading the code that no early return bypasses it.
- [x] 3.3 Check: make `initEthernet()` fail on purpose (for example, a wrong INT pin), then call `enableEthernet()` with the correct config. Verify that Ethernet comes up and each event is logged once.

## 4. Static IP before driver start (D3)

- [x] 4.1 Move the static IP/DNS application to `initEthernet()` before `esp_eth_start()`, with `dhcpc_stop` first. Simplify the static branch of the link-up handler so it fires `EthGotIP` and `InterfaceChanged` once and keeps the default-route and WiFi logic. Ignore `IP_EVENT_ETH_GOT_IP` in static mode.
- [x] 4.2 (Not done: skipped by maintainer decision.) Hardware check with `EventCallback` adapted to a static IP. Verify:
  - Plugging the cable gives exactly one `EthGotIP` and one `InterfaceChanged`.
  - Unplugging and re-plugging repeats the same pattern.
  - Wireshark on the PC shows no DHCP packets from the ESP32.

## 5. DHCP server mode (D4)

- [x] 5.1 Add to `EthernetConfig`: `dhcpServerEnabled`, `dhcpPoolStart`, `dhcpPoolSize`, and the `dhcpServer(ip, mask)` helper. Add `Event::EthClientAssigned` and `IPAddress ethernetPeerIP() const`. Verify that the existing examples build.
- [x] 5.2 Create the DHCP-server netif variant and set the lease range and no-router/no-DNS options before `esp_eth_start()`, with `esp_netif_dhcps_start()` as a fallback on link-up. Put everything behind `ESP_IDF_VERSION >= 5.1`. Make `begin()` fail with a log on older IDF, and make `beginApRouter()` reject the mode. Verify that the code builds for S3 (IDF 5.x).
- [x] 5.3 Add the `ethIsRoute()` helper and apply the local-only semantics in the accessors, the link handlers, the STA got-IP handler and `onWiFiEvent()`. Verify by reading the code that no `setDefaultNetif(m_ethNetif)` / `stopWiFi()` / `startWiFi()` / `InterfaceChanged` path is reachable in local-only mode.
- [x] 5.4 Handle `IP_EVENT_AP_STAIPASSIGNED`, filtered by `esp_netif == m_ethNetif`. Store the peer IP and fire `EthClientAssigned`. Implement the `ethernetPeerIP()` default for a single-address pool.
- [x] 5.5 Add `examples/EthDhcpServer/EthDhcpServer.cpp` and env `esp32s3_eth_dhcp_server`. The example uses reference-board pins, `resetPin = GPIO_NUM_9`, server 192.168.7.1/24, optional WiFi from build flags, event logging and a periodic ping to `ethernetPeerIP()`. Verify that it builds.
- [x] 5.6 Hardware check, PC set to DHCP. Verify:
  - The PC gets 192.168.7.2/24 with no gateway and no DNS (`ip addr` / `ip route`, `resolvectl`).
  - The example logs `EthClientAssigned 192.168.7.2`.
  - The ping succeeds both ways.
- [x] 5.7 Hardware check with WiFi STA connected to an Internet network at the same time. Verify:
  - `activeInterface()` reports WiFi.
  - An HTTP/NTP request to the Internet succeeds.
  - The ping to the peer keeps working.
  - Unplugging and re-plugging the cable leaves the WiFi connection untouched.
- [x] 5.8 Hardware check of a reboot with a kept lease: `ESP.restart()` while the PC keeps its lease. Verify that the PC still uses 192.168.7.2 and that `ethernetPeerIP()` returns it immediately after boot.

## 6. Documentation and release

- [x] 6.1 README:
  - "Reset pin" subsection.
  - "DHCP server on Ethernet (point-to-point)" section: API, local-only semantics, IDF ≥ 5.1, AP-Router incompatibility.
  - SPI2/FSPI vs HSPI warning.
  - Note about the static-IP event fix and the new `Event` value.
  - Add `EthDhcpServer` to the examples list.
  - Verify by reading that each new public field and method is documented.
- [x] 6.2 Bump the version to 0.4.0 in `library.json` and `library.properties`. Verify that `pio pkg pack` (or a build of an example that consumes the library) reports 0.4.0.
- [x] 6.3 Final regression: the maintainer builds every environment in `platformio.ini` and runs `EthWiFiFailover` on the reference board (cable unplug → WiFi, re-plug → Ethernet). Verify that the 0.3.3 failover behaviour is unchanged.
