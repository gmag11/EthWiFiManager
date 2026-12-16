# Proposal

## Why

The library is going to be used in an unattended device that talks to a PV inverter
over a point-to-point Ethernet cable, with no router and no DHCP server on the
link. Today that needs manual static IPs on both ends, and a factory reset of the
peer silently breaks the link. A code review for that use also found robustness
gaps that matter for unattended boards. The worst is that the W5500 is never
hardware-reset, so after a watchdog reboot it can stay in a stale state and
Ethernet is lost until a power cycle.

## What Changes

- **Hardware reset pin for SPI Ethernet modules.**
  - New `ethernet.resetPin`, defaulting to `GPIO_NUM_NC`, which keeps today's behaviour.
  - When the pin is set, the module is hardware-reset before the probe and the pin is handed to the ESP-IDF PHY driver.
- **Ethernet DHCP server mode**, which is opt-in.
  - The ESP32 serves addresses on the Ethernet link.
  - The pool defaults to one address, so the peer always gets the same IP, even after the ESP32 reboots.
  - No router and no DNS are offered.
  - The link is treated as local-only: it never becomes the default route and never stops the WiFi STA.
  - New event `EthClientAssigned(ip)` and accessor `ethernetPeerIP()`.
- **SPI probe bus ownership.** The probe frees the SPI bus only if the probe itself initialised it.
- **Static Ethernet IP applied before the driver starts.**
  - The DHCP client is stopped and the IP and DNS are set before `esp_eth_start()`.
  - `EthGotIP` / `InterfaceChanged` fire exactly once per link-up. Today they can be posted twice, depending on event-handler order.
- **Cleanup on failed Ethernet init.** A partial `initEthernet()` failure releases the netif, the event handlers and the driver objects it created, so `enableEthernet()` can retry without leaks or duplicate handlers.
- **README.**
  - Document the new options and the DHCP server example.
  - Warn that the Ethernet SPI host is owned by the ESP-IDF driver. On ESP32-S3, Arduino `SPIClass(FSPI)` is the same SPI2 peripheral, so other SPI devices must use `HSPI` (SPI3).
- New example `EthDhcpServer`, and the version is bumped to 0.4.0.

No breaking changes: every new behaviour is opt-in, and the defaults are unchanged.

## Capabilities

### New Capabilities

- `spi-ethernet-init`: bring-up of SPI Ethernet modules. This covers the hardware reset, probe detection with correct SPI bus ownership, and recovery from a failed initialisation.
- `ethernet-static-ip`: static IPv4 configuration of the Ethernet interface, and the events it raises on link-up.
- `ethernet-dhcp-server`: serving DHCP leases on the Ethernet link to a directly connected peer, as a local-only interface.

### Modified Capabilities

(none: the project has no specs yet)

## Impact

- Code:
  - `src/EthWiFiManager.h`: new `EthernetConfig` fields, a new `Event` value and a new accessor.
  - `src/EthWiFiManager.cpp`: `begin()`, `probeSpiModule()`, `initEthernet()` and the ETH/IP event handlers.
- Examples: new `examples/EthDhcpServer/`, with an environment in `platformio.ini`.
- Docs: `README.md`.
- Versions: `library.json` and `library.properties` go to 0.4.0.
- ESP-IDF:
  - The DHCP server mode needs ESP-IDF ≥ 5.1, which covers all of Arduino-ESP32 3.x. On older IDF it is rejected at `begin()` with a log message.
  - The other changes keep 4.x compatibility.
- `beginApRouter()` rejects the DHCP server mode, because in AP-Router mode Ethernet is the upstream.
