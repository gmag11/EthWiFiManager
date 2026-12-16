# ethernet-dhcp-server Specification

## Purpose

Lets the ESP32 hand out an IPv4 address to a device connected directly to its Ethernet port, so a point-to-point link works with the peer left at its factory DHCP-client settings.

## Requirements

### Requirement: Ethernet DHCP server mode
The Ethernet configuration SHALL offer an opt-in DHCP server mode in which the ESP32 uses a configured static address and netmask on the Ethernet interface and serves DHCP leases on that link. The mode SHALL be off by default.

#### Scenario: Peer with factory DHCP settings
- **WHEN** DHCP server mode is enabled with address 192.168.7.1/24 and a device configured as DHCP client is connected by cable
- **THEN** the device obtains an address in 192.168.7.0/24 and can be reached from the ESP32

### Requirement: Deterministic peer address
By default the lease pool SHALL start at the server address plus one, and a single peer SHALL always receive that first address, so its IP is stable across reboots. The application SHALL be able to override the first pool address and the pool size.

#### Scenario: Default pool
- **WHEN** DHCP server mode is enabled with address 192.168.7.1 and no pool settings
- **THEN** the peer is assigned 192.168.7.2

#### Scenario: ESP32 reboots while the peer keeps its lease
- **WHEN** the ESP32 restarts and the peer re-requests its previous address
- **THEN** the peer keeps 192.168.7.2 and `ethernetPeerIP()` returns 192.168.7.2 without waiting for a new lease

### Requirement: No routing or DNS offered
In DHCP server mode the DHCP offers SHALL NOT include a router (default gateway) option nor DNS server options, so the peer does not try to reach other networks through the ESP32.

#### Scenario: Offer contents
- **WHEN** the peer receives its lease
- **THEN** the lease carries address and netmask only, with no gateway and no DNS server

### Requirement: Ethernet as a local-only link
In DHCP server mode the Ethernet interface SHALL NOT become the default route, SHALL NOT stop or replace the WiFi STA connection, and SHALL NOT take part in Ethernet/WiFi failover. `status()`, `isConnected()`, `activeInterface()`, `localIP()`, `gatewayIP()` and `subnetMask()` SHALL describe only the WiFi STA connection in this mode, while `ethernetLinkUp()`, `ethernetHasIP()` and `getEthernetIP()` SHALL describe the Ethernet link.

#### Scenario: WiFi and local Ethernet at the same time
- **WHEN** DHCP server mode is enabled, WiFi STA is enabled and connected to a network with Internet access, and the peer is connected by cable
- **THEN** traffic to the Internet keeps going through WiFi, traffic to the peer's subnet goes through Ethernet, and `activeInterface()` reports WiFi

#### Scenario: WiFi disabled
- **WHEN** DHCP server mode is enabled and WiFi is disabled
- **THEN** the peer is reachable over Ethernet and `isConnected()` reports false

### Requirement: Peer address notification
When a lease is assigned on the Ethernet interface, the library SHALL fire an `EthClientAssigned` event carrying the assigned address. `ethernetPeerIP()` SHALL return the most recently assigned address, or, before any assignment, the first address of the pool when the pool has a single address, and 0.0.0.0 otherwise.

#### Scenario: Lease assigned
- **WHEN** the peer obtains its lease
- **THEN** the application receives `EthClientAssigned` with the peer address, and `ethernetPeerIP()` returns that address

#### Scenario: Lease events of other interfaces
- **WHEN** a station obtains a lease from the WiFi soft-AP
- **THEN** no `EthClientAssigned` event is fired

### Requirement: Unsupported combinations are rejected
Enabling DHCP server mode SHALL make `begin()` fail with a log message when built against ESP-IDF older than 5.1, and `beginApRouter()` SHALL fail with a log message when its Ethernet configuration has DHCP server mode enabled.

#### Scenario: AP-Router with DHCP server
- **WHEN** `beginApRouter()` is called with DHCP server mode enabled on Ethernet
- **THEN** it returns false and logs that DHCP server mode cannot be used for the AP-Router upstream
