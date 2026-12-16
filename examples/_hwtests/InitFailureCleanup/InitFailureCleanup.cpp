/**
 * Hardware test for task 3.3 (spi-ethernet-init: "Failed Ethernet initialisation leaves
 * no residue").
 *
 * The Ethernet configuration is valid for the probe (the W5500 is detected) but makes
 * the ESP-IDF MAC constructor fail: no INT pin and no polling period. Every
 * enableEthernet() call therefore fails inside initEthernet(), after the netif and the
 * event handlers have been created. After each failure the library must have released
 * everything: no extra netif, the SPI bus it initialised freed, no Ethernet events, and
 * a stable heap.
 *
 * Note: the library has no API to change the Ethernet configuration after begin(), so a
 * "fail, then succeed with the corrected config" sequence cannot be driven from an
 * application. Repeated failures with stable resources show the same property: each
 * retry starts from a clean state.
 *
 * Hardware: Waveshare ESP32-S3-ETH (no cable needed).
 * Not part of the public examples (not exported, not listed in library.json).
 */

#include <Arduino.h>
#include <EthWiFiManager.h>
#include <esp_netif.h>
#include <esp_private/spi_common_internal.h>

static EthWiFiManager network;
static volatile int s_ethEvents = 0;

static constexpr int RETRIES = 5;
static constexpr int HEAP_TOLERANCE = 512; // bytes; allocator noise, not a leak per retry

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
    Serial.println("\n=== HW test 3.3: cleanup after a failed Ethernet init ===");

    network.onEvent([](EthWiFiManager::Event event, IPAddress) {
        switch (event)
        {
        case EthWiFiManager::Event::EthLinkUp:
        case EthWiFiManager::Event::EthLinkDown:
        case EthWiFiManager::Event::EthGotIP:
        case EthWiFiManager::Event::EthClientAssigned:
        case EthWiFiManager::Event::EthernetDisabled:
            ++s_ethEvents;
            break;
        default:
            break;
        }
    });

    EthWiFiManager::Config config;
    config.logTag = "HwTest33";
    config.wifi.enabled = false;
    config.ethernet.enabled = false; // begin() must succeed; Ethernet is tried later
    config.ethernet.mode = EthWiFiManager::EthernetMode::Spi;
    config.ethernet.spiModule = EthWiFiManager::SpiModule::W5500;
    config.ethernet.spiHost = SPI2_HOST;
    config.ethernet.sckPin = GPIO_NUM_13;
    config.ethernet.misoPin = GPIO_NUM_12;
    config.ethernet.mosiPin = GPIO_NUM_11;
    config.ethernet.csPin = GPIO_NUM_14;
    config.ethernet.intPin = GPIO_NUM_NC; // makes esp_eth_mac_new_w5500() fail
    config.ethernet.resetPin = GPIO_NUM_9;

    const bool started = network.begin(config);
    check("begin() with Ethernet disabled", started, started ? "true" : "false");

    const size_t netifsBefore = esp_netif_get_nr_of_ifs();
    char buf[96];

    // First failure: may install lazily created, process-wide services (GPIO ISR service,
    // event loop structures), so the heap baseline is taken after it.
    bool firstFailed = !network.enableEthernet();
    check("enableEthernet() #1 fails", firstFailed, firstFailed ? "returned false" : "returned true");
    const uint32_t heapBaseline = ESP.getFreeHeap();

    bool allFailed = firstFailed;
    bool netifsStable = esp_netif_get_nr_of_ifs() == netifsBefore;
    bool busFreed = spi_bus_get_attr(SPI2_HOST) == nullptr;
    bool driverAbsent = !network.isEthernetEnabled();

    for (int i = 2; i <= RETRIES + 1; ++i)
    {
        const bool failed = !network.enableEthernet();
        const size_t nifs = esp_netif_get_nr_of_ifs();
        const bool freed = spi_bus_get_attr(SPI2_HOST) == nullptr;
        Serial.printf("[TEST]   retry #%d: failed=%d netifs=%u busFreed=%d heap=%lu\n", i, failed,
                      (unsigned)nifs, freed, (unsigned long)ESP.getFreeHeap());
        allFailed &= failed;
        netifsStable &= (nifs == netifsBefore);
        busFreed &= freed;
        driverAbsent &= !network.isEthernetEnabled();
    }

    const long heapDrift = (long)heapBaseline - (long)ESP.getFreeHeap();
    check("every retry fails cleanly", allFailed, "enableEthernet() returned false each time");
    snprintf(buf, sizeof(buf), "netifs before=%u now=%u", (unsigned)netifsBefore, (unsigned)esp_netif_get_nr_of_ifs());
    check("no Ethernet netif left behind", netifsStable, buf);
    check("SPI bus released after each failure", busFreed, "spi_bus_get_attr(SPI2_HOST) == NULL");
    check("no Ethernet driver left installed", driverAbsent, "isEthernetEnabled() == false");
    snprintf(buf, sizeof(buf), "%d events", (int)s_ethEvents);
    check("no Ethernet events fired", s_ethEvents == 0, buf);
    snprintf(buf, sizeof(buf), "drift=%ld bytes over %d retries (tolerance %d)", heapDrift, RETRIES, HEAP_TOLERANCE);
    check("heap stable across retries", heapDrift <= HEAP_TOLERANCE, buf);

    Serial.printf("=== RESULT: %s (%d failure(s)) ===\n", s_failures == 0 ? "PASS" : "FAIL", s_failures);
}

void loop()
{
    delay(1000);
}
