/**
 * Hardware test for task 2.2 (spi-ethernet-init: "Probe respects SPI bus ownership").
 *
 * The application initialises SPI2_HOST itself, with a recognisable max_transfer_sz,
 * before calling begin(). The library must use that bus as it is: the probe must not
 * free it and initEthernet() must not re-create it with its own settings.
 *
 * Detection: version 0.3.3 freed the bus after the probe and re-initialised it with
 * max_transfer_sz = 0, so the bus attributes read back after begin() would no longer
 * carry the application's value.
 *
 * Hardware: Waveshare ESP32-S3-ETH. Optional: a PC (DHCP client) on the Ethernet port
 * to also check that Ethernet works on the application-owned bus.
 * Not part of the public examples (not exported, not listed in library.json).
 */

#include <Arduino.h>
#include <EthWiFiManager.h>
#include <driver/spi_master.h>
#include <esp_private/spi_common_internal.h>

static EthWiFiManager network;
static volatile bool s_linkUp = false;
static volatile bool s_leased = false;

static constexpr int APP_MAX_TRANSFER = 1234;   // value the library would never choose
static constexpr uint32_t LINK_WAIT_MS = 20000;

static int busMaxTransfer()
{
    const spi_bus_attr_t *attr = spi_bus_get_attr(SPI2_HOST);
    return attr != nullptr ? attr->bus_cfg.max_transfer_sz : -1; // -1 = bus not initialised
}

static int s_failures = 0;
static void check(const char *name, bool ok, const char *detail)
{
    Serial.printf("[TEST] %-44s %s  (%s)\n", name, ok ? "PASS" : "FAIL", detail);
    if (!ok)
    {
        ++s_failures;
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n=== HW test 2.2: SPI bus ownership ===");

    // 1. The application owns SPI2_HOST.
    spi_bus_config_t bus = {};
    bus.mosi_io_num = GPIO_NUM_11;
    bus.miso_io_num = GPIO_NUM_12;
    bus.sclk_io_num = GPIO_NUM_13;
    bus.quadwp_io_num = GPIO_NUM_NC;
    bus.quadhd_io_num = GPIO_NUM_NC;
    bus.max_transfer_sz = APP_MAX_TRANSFER;
    const esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO);
    char buf[64];
    snprintf(buf, sizeof(buf), "%s", esp_err_to_name(err));
    check("application initialises SPI2_HOST", err == ESP_OK, buf);
    const int before = busMaxTransfer();

    network.onEvent([](EthWiFiManager::Event event, IPAddress) {
        if (event == EthWiFiManager::Event::EthLinkUp)
        {
            s_linkUp = true;
        }
        else if (event == EthWiFiManager::Event::EthClientAssigned)
        {
            s_leased = true;
        }
    });

    // 2. Start the library on that bus (WiFi off, DHCP server so a PC can be the peer).
    EthWiFiManager::Config config;
    config.logTag = "HwTest22";
    config.wifi.enabled = false;
    config.ethernet.mode = EthWiFiManager::EthernetMode::Spi;
    config.ethernet.spiModule = EthWiFiManager::SpiModule::W5500;
    config.ethernet.spiHost = SPI2_HOST;
    config.ethernet.sckPin = GPIO_NUM_13;
    config.ethernet.misoPin = GPIO_NUM_12;
    config.ethernet.mosiPin = GPIO_NUM_11;
    config.ethernet.csPin = GPIO_NUM_14;
    config.ethernet.intPin = GPIO_NUM_10;
    config.ethernet.resetPin = GPIO_NUM_9;
    config.ethernet.dhcpServer(IPAddress(192, 168, 7, 1), IPAddress(255, 255, 255, 0));

    const bool started = network.begin(config);
    check("begin() succeeds on an application-owned bus", started, started ? "true" : "false");

    // 3. The bus must still be the application's one.
    const int after = busMaxTransfer();
    snprintf(buf, sizeof(buf), "max_transfer_sz before=%d after=%d", before, after);
    check("bus kept (not freed and re-created)", after == APP_MAX_TRANSFER, buf);
    check("Ethernet driver installed", network.isEthernetEnabled(),
          network.isEthernetEnabled() ? "true" : "false");

    // 4. Optional: Ethernet really works on that bus.
    Serial.printf("[TEST] Waiting up to %lu s for a peer on the cable...\n", (unsigned long)(LINK_WAIT_MS / 1000));
    const uint32_t t0 = millis();
    while (millis() - t0 < LINK_WAIT_MS && !s_leased)
    {
        delay(100);
    }
    if (!s_linkUp)
    {
        Serial.println("[TEST] Ethernet link                                 SKIP  (no cable / peer connected)");
    }
    else
    {
        check("peer leased an address over Ethernet", s_leased,
              network.ethernetPeerIP().toString().c_str());
    }

    Serial.printf("=== RESULT: %s (%d failure(s)) ===\n", s_failures == 0 ? "PASS" : "FAIL", s_failures);
}

void loop()
{
    delay(1000);
}
