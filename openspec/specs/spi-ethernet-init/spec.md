# spi-ethernet-init Specification

## Purpose

Brings up SPI Ethernet modules (W5500, DM9051, KSZ8851SNL) reliably: hardware reset, detection probe without disturbing other users of the SPI bus, and clean recovery when initialisation fails.

## Requirements

### Requirement: Optional hardware reset of the SPI Ethernet module
The Ethernet configuration SHALL offer an optional reset pin for SPI Ethernet modules, unset by default. When the reset pin is set, the library SHALL drive it low for at least 500 µs, release it, and wait for the module to become ready before probing the module. When the reset pin is unset, the library SHALL NOT drive any reset line, preserving the previous behaviour.

#### Scenario: Module recovers after a warm reboot
- **WHEN** the reset pin is configured and the ESP32 restarts without a power cycle while the module is in an arbitrary state
- **THEN** the module is hardware-reset before the probe, the probe detects it, and Ethernet comes up

#### Scenario: No reset pin configured
- **WHEN** the reset pin is left at its default (unset)
- **THEN** no GPIO is driven as a reset line and start-up behaves as in version 0.3.3

### Requirement: Probe respects SPI bus ownership
When probing for the SPI Ethernet module, the library SHALL release the SPI bus afterwards only if the probe itself initialised that bus. If the bus was already initialised by other code, the library SHALL leave it initialised.

#### Scenario: Bus initialised by the application beforehand
- **WHEN** the application has already initialised the Ethernet SPI host before calling `begin()`
- **THEN** after the probe the bus is still initialised and usable by the application

#### Scenario: Bus initialised by the probe
- **WHEN** the SPI host was not initialised before `begin()`
- **THEN** the probe initialises it, removes its temporary device and frees the bus before the driver initialisation starts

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
