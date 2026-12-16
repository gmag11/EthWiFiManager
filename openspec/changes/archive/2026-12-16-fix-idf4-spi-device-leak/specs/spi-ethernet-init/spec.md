# Spec Delta

## MODIFIED Requirements

### Requirement: Failed Ethernet initialisation leaves no residue
If Ethernet initialisation fails at any step, the library SHALL release every resource that step sequence created and report failure. This applies on every supported ESP-IDF version and SPI module. The resources are:
- the network interface;
- the registered event handlers;
- the driver and the MAC/PHY objects;
- the SPI device it attached to the bus;
- the SPI bus, if the library initialised it.

A later call to `enableEthernet()` SHALL be able to retry from a clean state, with no duplicated event handlers, network interfaces or SPI devices.

#### Scenario: Repeated failed initialisation
- **WHEN** Ethernet initialisation fails part-way and the application calls `enableEthernet()` again several times, each attempt failing
- **THEN** after every attempt:
  - the number of network interfaces is unchanged;
  - the SPI bus the library initialised is free;
  - no Ethernet driver remains installed;
  - no Ethernet/IP event reaches the application;
  - free heap does not grow steadily.

#### Scenario: SPI device attached by the library on ESP-IDF 4.x
- **WHEN** the library runs on ESP-IDF 4.x with a W5500, DM9051 or KSZ8851SNL module and Ethernet initialisation fails after the SPI device was attached
- **THEN** the device is removed from the bus exactly once (by the MAC driver or by the library) before the library frees the bus, so `spi_bus_free()` succeeds
