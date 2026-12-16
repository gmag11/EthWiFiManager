# ethernet-static-ip Specification

## Purpose

Defines how a static IPv4 configuration is applied to the Ethernet interface and which events the application receives when the link comes up with that configuration.

## Requirements

### Requirement: Static IP configured before the interface starts
When the Ethernet interface is configured with a static IP, the library SHALL stop the DHCP client and apply the IP address, gateway, netmask and DNS servers before the Ethernet driver is started, so that no DHCP request is ever sent on that interface.

#### Scenario: No DHCP traffic with static IP
- **WHEN** Ethernet is configured with a static IP and the cable is connected
- **THEN** the ESP32 sends no DHCP DISCOVER or REQUEST on the Ethernet link and is reachable at the configured address

### Requirement: Single got-IP notification per link-up
With a static IP, each Ethernet link-up SHALL produce exactly one `EthGotIP` event and exactly one `InterfaceChanged` event carrying the configured address, independent of the order in which ESP-IDF event handlers run.

#### Scenario: Cable plugged in
- **WHEN** the Ethernet cable is connected with a static IP configured
- **THEN** the application receives `EthLinkUp`, then one `EthGotIP` and one `InterfaceChanged` with the static address

#### Scenario: Cable re-plugged
- **WHEN** the cable is unplugged and plugged in again
- **THEN** the application receives `EthLinkDown` for the unplug and again exactly one `EthGotIP` and one `InterfaceChanged` for the re-plug
