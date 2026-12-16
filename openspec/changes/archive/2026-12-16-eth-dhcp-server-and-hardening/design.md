# Design

## Context

See proposal.md (Why) for the motivation. These are the code facts that shape the approach. They were checked against version 0.3.3 and against the ESP-IDF 5.5 sources shipped with Arduino-ESP32 3.3.x.

- Start-up order in `begin()` is: `initCore()`, `initWiFi()`, `probeSpiModule()`, `initEthernet()`, `startWiFi()`. The probe runs **before** the ESP-IDF driver exists, so a reset done only by the PHY driver would come too late for the probe.
- `probeSpiModule()` accepts `ESP_ERR_INVALID_STATE` from `spi_bus_initialize()`, which means the bus was already initialised by someone else. It then always calls `spi_bus_free()`.
- Static IP is applied today inside the `ETHERNET_EVENT_CONNECTED` handler. In `esp_netif_lwip.c`, `esp_netif_set_ip_info()` posts `IP_EVENT_ETH_GOT_IP` only when the netif is already up, because the ETH netif has `ESP_NETIF_FLAG_EVENT_IP_MODIFIED`. Whether it is up at that moment depends on whether the netif glue's link-up handler ran before ours.
  - If the glue ran first, IDF posts GOT_IP and `onIpEvent()` fires `EthGotIP` / `InterfaceChanged` a second time.
  - `esp_netif_up()` alone never posts GOT_IP. However, `esp_netif_action_connected()` (in `esp_netif_handlers.c`, run by the glue on link-up) posts `IP_EVENT_ETH_GOT_IP` itself. It does so for a netif with the DHCP_CLIENT flag whose client is STOPPED and that has a valid static IP. So with a static IP, IDF always posts GOT_IP on link-up. That was found during implementation, and D3 handles it by ignoring that event.
- `initEthernet()` returns early on many error paths. It leaves behind the netif, the ETH/IP handlers already registered, the MAC/PHY objects and the driver.
- ESP-IDF event `IP_EVENT_AP_STAIPASSIGNED` carries `esp_netif`, `ip` and `mac` (IDF 5.x). It is posted by the lwIP DHCP server of **any** netif that has `ESP_NETIF_DHCP_SERVER`, not only the soft-AP.
- `esp_netif_start()` starts the DHCP server automatically when the netif's flags include `ESP_NETIF_DHCP_SERVER`.
- The IDF W5500 PHY `reset_hw()` toggles `reset_gpio_num` with a 100 µs assert. The W5500 datasheet requires at least 500 µs, so we do our own reset.

## Goals / Non-Goals

**Goals:**
- Every new behaviour is opt-in. With 0.3.3 configurations, the observable behaviour stays identical, apart from the duplicate static-IP event, which is a bug fix.
- DHCP server mode must work with WiFi STA enabled at the same time: Ethernet is the local peer link, WiFi is the Internet link.

**Non-Goals:**
- Multiple peers or a switch on the DHCP-server link. The pool can be larger, but the library only tracks the last assigned address.
- DHCP server mode on ESP-IDF < 5.1 (Arduino-ESP32 2.x).
- Hardware reset for the internal EMAC PHY. It already has `emacPhyResetPin` and stays as it is.
- Persisting lease tables across reboots.

## Decisions

### D1. Library-driven hardware reset before the probe, pin also passed to the PHY driver

- New field `gpio_num_t resetPin = GPIO_NUM_NC` in `EthernetConfig`, used by the SPI modules.
- In `begin()` and `enableEthernet()`, just before `probeSpiModule()`: configure the pin as an output, drive it low for 1 ms, drive it high, wait 10 ms.
  - The W5500 needs at least 500 µs of reset assertion and about 1 ms for its PLL to lock. DM9051 and KSZ8851SNL are well within 10 ms.
- `phyCfg.reset_gpio_num = resetPin` is set too, so the driver's own `reset_hw()` resets the PHY again during `esp_eth_driver_install()`. This is harmless, keeps the driver consistent, and covers driver-initiated resets.
- **Alternative rejected:** passing the pin only to the PHY driver. It runs after the probe, so a stuck chip would still fail detection.
- The reference board uses GPIO9. The default stays NC for backward compatibility, and the example and README show `resetPin = GPIO_NUM_9`.

### D2. The probe remembers whether it owns the bus

- `probeSpiModule()` records `bool ownsBus = (spi_bus_initialize(...) == ESP_OK)`.
- It calls `spi_bus_free()` only if `ownsBus` is true, both on its error paths and at the end.
- `initEthernet()` records ownership in the same way (`m_ethOwnsSpiBus`), for D5.

### D3. Static IP applied before `esp_eth_start()`, with the library as the single emitter of `EthGotIP`

- In `initEthernet()`, after `esp_netif_attach()` and before `esp_eth_start()`, when `useDhcp == false`:
  - Call `esp_netif_dhcpc_stop()`, then `esp_netif_set_ip_info()`, then `esp_netif_set_dns_info()`.
  - The netif is not up yet, so `esp_netif_set_ip_info()` posts nothing. On link-up, IDF's `esp_netif_action_connected()` still posts its own GOT_IP for the static address (see Context).
- The `ETHERNET_EVENT_CONNECTED` handler, in static mode, no longer touches the DHCP client or the IP. It sets `m_ethHasIp`, then fires `EthGotIP` and `InterfaceChanged` exactly once, then keeps the current default-route, DNS and stop-WiFi logic.
- `onIpEvent(IP_EVENT_ETH_GOT_IP)` ignores the event whenever `useDhcp == false` (static IP and DHCP-server mode) and logs at debug level. This is required, not just defensive, because IDF posts it on every static link-up.
- **Alternative rejected:** keeping the logic in the link-up handler and de-duplicating with a flag. It stays order-dependent and still lets a DHCP DISCOVER escape between start and link-up.

### D4. DHCP server mode as a "local link" netif

**Configuration API**, following the style of `config()`:

```cpp
cfg.ethernet.dhcpServer(IPAddress(192,168,7,1), IPAddress(255,255,255,0));
// optional overrides:
cfg.ethernet.dhcpPoolStart = IPAddress(192,168,7,2); // default: server IP + 1
cfg.ethernet.dhcpPoolSize  = 1;                      // default: 1
```

`dhcpServer()` sets `localIP`, `subnet` and `dhcpServerEnabled = true`, and sets `useDhcp = false`.

**Netif creation:**
- Start from `ESP_NETIF_INHERENT_DEFAULT_ETH()` and change:
  - `flags = ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP`: no DHCP client and no IP_MODIFIED events. AUTOUP is needed because `esp_netif_start()` starts the DHCP server only when the lwIP netif is already up, and `esp_netif_up()` on link-up does not start it.
  - `ip_info` points to the server address.
  - `get_ip_event = lost_ip_event = 0`.
  - `route_prio = 1`, the lowest, so it is never chosen as the default.
- Before `esp_eth_start()`:
  - `esp_netif_dhcps_stop()`.
  - `esp_netif_dhcps_option(SET, ESP_NETIF_REQUESTED_IP_ADDRESS, dhcps_lease_t{enable, start, start+size-1})`. ESP-IDF rejects `start >= end`, so a pool size of 1 is passed as `{start, start+1}`. The DHCP server hands out the lowest free address, so a single peer always gets `start`.
  - Then `esp_netif_dhcps_start()`. Before the netif is up, this only moves the state from STOPPED back to INIT, so the server starts together with the netif.
  - `ESP_NETIF_ROUTER_SOLICITATION_ADDRESS` with `offer = 0` (no router).
  - `ESP_NETIF_DOMAIN_NAME_SERVER` with `offer = 0` (no DNS).
- `esp_netif_start()`, run by the glue on `ETHERNET_EVENT_START`, then starts the server. As a safety net, the link-up handler calls `esp_netif_dhcps_start()` if the server is not started yet.

**Local-only semantics:**
- A private helper `bool ethIsRoute() const { return m_ethHasIp && !m_ethLocalOnly; }` replaces the checks that today use `m_ethHasIp` to mean "Ethernet carries the route". Those checks are in `status()`, `localIP()`, `gatewayIP()`, `subnetMask()`, `activeInterface()`, `isConnected()`, the STA got-IP handler and `onWiFiEvent()`.
- Ethernet accessors (`ethernetLinkUp()`, `ethernetHasIP()`, `getEthernetIP()`) are unchanged.
- In local-only mode, the link-up and link-down handlers only update the state and fire `EthLinkUp` / `EthGotIP(serverIp)` / `EthLinkDown`. They never call `setDefaultNetif()`, `stopWiFi()`, `startWiFi()` or `applyDnsFromNetif()`, and fire no `InterfaceChanged`, because the active route did not change.
- `begin()` starts WiFi when it is enabled, exactly as today, so failover state is irrelevant.
- lwIP picks the outgoing netif by subnet match before falling back to the default netif. So traffic to the peer goes over Ethernet even while WiFi is the default route.

**Peer notification:**
- Register `IP_EVENT_AP_STAIPASSIGNED`. In the handler, act only when `event->esp_netif == m_ethNetif`: store `m_ethPeerIp` and fire `EthClientAssigned(ip)`.
- The soft-AP leases (`enableAP()`) share the event and are filtered out by the netif check.
- `ethernetPeerIP()` returns `m_ethPeerIp`. If nothing has been assigned yet and the pool size is 1, it returns the pool start (see spec).

**Guards:**
- The whole DHCP-server code path is inside `#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)`. The config fields always exist, so user code compiles everywhere. `begin()` returns false with an error log when `dhcpServerEnabled` is set on an older IDF.
- `beginApRouter()` returns false when `config.ethernet.dhcpServerEnabled` is set.

**Alternative rejected:** advertising the ESP32 as gateway, as the soft-AP does. The peer would then try to reach the Internet through a device that does not route. Offering neither router nor DNS is the honest configuration for a local link.

### D5. Ethernet init uses a single teardown routine

- A private `teardownEthernet()` releases, in reverse order, only what exists:
  - `esp_eth_stop()` if started.
  - `esp_eth_del_netif_glue()`.
  - `esp_eth_driver_uninstall()`, or `mac->del()` / `phy->del()` if the driver was never installed.
  - Unregister the ETH_EVENT and IP_EVENT ETH handlers, plus the AP_STAIPASSIGNED handler from D4.
  - `esp_netif_destroy()`.
  - `spi_bus_free()` if `m_ethOwnsSpiBus` is true.
  - Reset the members to null/false.
- Every early `return false` in `initEthernet()` goes through it. Handler registration uses `esp_event_handler_instance_register()`, so the instances can be unregistered precisely.
- `enableEthernet()` can then retry `initEthernet()` from a clean state.

### D6. Documentation and versioning

- README:
  - A "Reset pin" subsection.
  - A "DHCP server on Ethernet (point-to-point)" section with the API, the local-only semantics and the IDF ≥ 5.1 requirement.
  - A warning in "Configuring the SPI Ethernet Module": the Ethernet SPI host is owned by the ESP-IDF driver, and on ESP32-S3 / C3 Arduino `FSPI` is that same SPI2 peripheral, so other Arduino SPI devices must use `HSPI` (SPI3).
- New example `examples/EthDhcpServer/EthDhcpServer.cpp`, with env `esp32s3_eth_dhcp_server` in `platformio.ini`.
  - It uses the reference-board pins plus `resetPin = GPIO_NUM_9`, enables WiFi from build flags, and logs `EthClientAssigned`.
  - It pings the peer periodically.
- Version 0.4.0 in `library.json` and `library.properties`.

## Risks / Trade-offs

- **[Risk]** The lwIP DHCP server bound to an Ethernet netif is less exercised in IDF than on the soft-AP. **Mitigation:** verify on the reference board with a PC as the peer (DHCP client), and with WiFi STA connected at the same time. The explicit `esp_netif_dhcps_start()` on link-up covers a server that did not start with the netif.
- **[Risk]** A peer that keeps an old lease from another network and never re-requests it would stay unreachable. **Mitigation:** the link goes down and up when the ESP32 resets the W5500 (D1), which makes standard DHCP clients re-acquire. This is documented in the README.
- **[Risk]** D3 changes when events fire in static mode. Applications that relied on the duplicate event, which is unlikely, will see one fewer. **Mitigation:** documented in the changelog section of the README.
- **[Trade-off]** The double reset (library plus PHY driver) adds about 10 ms to start-up. This is accepted for simplicity.
- **[Risk]** `esp_event_handler_instance_register()` differs between IDF 4.x and 5.x. **Mitigation:** the API exists since IDF 4.1, so all supported versions have it.

## Migration Plan

There is nothing to migrate: all new options default to the 0.3.3 behaviour. Release as 0.4.0, a minor bump, because the public API grows: new config fields, `Event::EthClientAssigned` and `ethernetPeerIP()`.

Adding a value to `enum class Event` can trigger `-Wswitch` warnings in applications that switch over all events without a `default`. This is noted in the README.
