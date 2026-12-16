/**
 * EthDhcpServer — point-to-point Ethernet link where the ESP32 is the DHCP server
 *
 * A device (PC, inverter, PLC...) is connected straight to the Ethernet port with
 * a cable and no router. The ESP32 serves it the address 192.168.7.2 (server + 1),
 * offering neither a gateway nor DNS servers. Ethernet is a local-only link:
 * if WiFi is enabled it stays the default route to the Internet.
 *
 * Hardware:
 *   - Default: Waveshare ESP32-S3-ETH (W5500 on SPI2_HOST, RST on GPIO9).
 *   - With -DETHDHCP_INTERNAL_EMAC: ESP32 classic with internal EMAC + LAN8720A,
 *     pins of the WT32-ETH01 / WT32-ETH02 boards.
 * Requires ESP-IDF >= 5.1 (Arduino-ESP32 3.x).
 *
 * WiFi is optional. To enable it, pass the credentials as build flags, e.g.
 *   build_flags = -DWIFI_SSID=\"MyNetwork\" -DWIFI_PASS=\"MyPassword\"
 * Without them WiFi is disabled and only the Ethernet link is used.
 */

#include <Arduino.h>
#include <EthWiFiManager.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <ping/ping_sock.h>
#include <lwip/ip4_addr.h>

static EthWiFiManager network;

static constexpr uint32_t PING_INTERVAL_MS = 5000;
static volatile bool s_pingInProgress = false;

// Counts software restarts (survives ESP.restart(), cleared by power-on), so repeated
// warm reboots can be checked from the log. Send 'r' over the serial port to restart.
RTC_NOINIT_ATTR static uint32_t s_bootMagic;
RTC_NOINIT_ATTR static uint32_t s_bootCount;
static constexpr uint32_t BOOT_MAGIC = 0xE7D4C0DE;

#if defined(WIFI_SSID) && defined(WIFI_PASS)
// NTP over WiFi proves that Internet traffic leaves through WiFi while Ethernet
// serves the local peer. Started from loop() once WiFi has an IP.
static volatile bool s_wifiGotIp = false;
static bool s_ntpStarted = false;
#endif

static const char *eventName(EthWiFiManager::Event ev)
{
    switch (ev)
    {
    case EthWiFiManager::Event::EthLinkUp:         return "EthLinkUp";
    case EthWiFiManager::Event::EthLinkDown:       return "EthLinkDown";
    case EthWiFiManager::Event::EthGotIP:          return "EthGotIP";
    case EthWiFiManager::Event::WiFiConnected:     return "WiFiConnected";
    case EthWiFiManager::Event::WiFiDisconnected:  return "WiFiDisconnected";
    case EthWiFiManager::Event::WiFiGotIP:         return "WiFiGotIP";
    case EthWiFiManager::Event::InterfaceChanged:  return "InterfaceChanged";
    case EthWiFiManager::Event::EthernetDisabled:  return "EthernetDisabled";
    case EthWiFiManager::Event::EthClientAssigned: return "EthClientAssigned";
    default:                                       return "Unknown";
    }
}

static void onPingSuccess(esp_ping_handle_t hdl, void *)
{
    uint32_t elapsedMs = 0;
    esp_ping_get_profile(hdl, ESP_PING_PROF_TIMEGAP, &elapsedMs, sizeof(elapsedMs));
    Serial.printf("[PING] %s: reply time=%lu ms\n",
                  network.ethernetPeerIP().toString().c_str(), (unsigned long)elapsedMs);
}

static void onPingTimeout(esp_ping_handle_t, void *)
{
    Serial.printf("[PING] %s: timeout\n", network.ethernetPeerIP().toString().c_str());
}

static void onPingEnd(esp_ping_handle_t hdl, void *)
{
    esp_ping_delete_session(hdl);
    s_pingInProgress = false;
}

/// Send one ping to the peer, if the link is up and its address is known.
static void pingPeer()
{
    if (s_pingInProgress || !network.ethernetLinkUp())
        return;

    const IPAddress peer = network.ethernetPeerIP();
    if (peer == IPAddress(0, 0, 0, 0))
        return;

    ip_addr_t target = {};
    target.u_addr.ip4.addr = (uint32_t)peer; // IPAddress keeps the address in network byte order
    target.type = IPADDR_TYPE_V4;

    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    cfg.target_addr = target;
    cfg.count = 1;
    cfg.timeout_ms = 2000;

    esp_ping_callbacks_t cbs = {};
    cbs.on_ping_success = onPingSuccess;
    cbs.on_ping_timeout = onPingTimeout;
    cbs.on_ping_end = onPingEnd;

    esp_ping_handle_t ping;
    if (esp_ping_new_session(&cfg, &cbs, &ping) == ESP_OK)
    {
        s_pingInProgress = true;
        esp_ping_start(ping);
    }
    else
    {
        Serial.println("[PING] Failed to create ping session");
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1500);

    const esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_POWERON || s_bootMagic != BOOT_MAGIC)
    {
        s_bootMagic = BOOT_MAGIC;
        s_bootCount = 0;
    }
    ++s_bootCount;
    Serial.printf("[BOOT] #%lu reset reason=%d (%s) | send 'r' to restart\n",
                  (unsigned long)s_bootCount, (int)reason,
                  reason == ESP_RST_SW ? "software" : reason == ESP_RST_POWERON ? "power-on" : "other");

    // Register the callback before begin() so no events are missed.
    network.onEvent([](EthWiFiManager::Event event, IPAddress ip) {
        Serial.printf("[EVENT] %-20s  ip=%s\n", eventName(event), ip.toString().c_str());
#if defined(WIFI_SSID) && defined(WIFI_PASS)
        if (event == EthWiFiManager::Event::WiFiGotIP)
        {
            s_wifiGotIp = true; // keep the callback short: NTP is started from loop()
        }
#endif
    });

    EthWiFiManager::Config config;
    config.logTag = "EthDhcp";

#if defined(WIFI_SSID) && defined(WIFI_PASS)
    // Diagnostic: show the SSID exactly as compiled and the 2.4 GHz networks in range,
    // so a NO_AP_FOUND (reason 201) can be traced to a typo, a 5 GHz-only network or
    // coverage. Runs before begin() so it does not race with the STA connection.
    {
        const char *ssid = WIFI_SSID;
        Serial.printf("[SCAN] Configured SSID: [%s] (%u chars)\n", ssid, (unsigned)strlen(ssid));
        WiFi.mode(WIFI_STA);
        const int16_t n = network.scanNetworks();
        if (n < 0)
        {
            Serial.printf("[SCAN] Scan failed (%d)\n", n);
        }
        else
        {
            Serial.printf("[SCAN] %d network(s) found:\n", n);
            for (int16_t i = 0; i < n; ++i)
            {
                const String found = network.scannedSSID(i);
                Serial.printf("[SCAN]   %s ch=%2ld rssi=%4ld auth=%d [%s]\n",
                              found == ssid ? "*" : " ",
                              (long)network.scannedChannel(i), (long)network.scannedRSSI(i),
                              (int)network.scannedEncryptionType(i), found.c_str());
            }
            network.scanDelete();
        }
    }

    config.wifi.enabled       = true;
    config.wifi.ssid          = WIFI_SSID;
    config.wifi.password      = WIFI_PASS;
    config.wifi.autoReconnect = true;
#else
    config.wifi.enabled = false;
#endif

    config.ethernet.enabled   = true;
#if defined(ETHDHCP_INTERNAL_EMAC)
    // WT32-ETH01 / WT32-ETH02: internal EMAC + LAN8720A over RMII.
    config.ethernet.mode                  = EthWiFiManager::EthernetMode::InternalEmac;
    config.ethernet.emacPhyChip           = EthWiFiManager::EmacPhyChip::LAN8720;
    config.ethernet.emacPhyAddr           = 1;
    config.ethernet.emacMdcPin            = GPIO_NUM_23;
    config.ethernet.emacMdioPin           = GPIO_NUM_18;
    config.ethernet.emacPhyResetPin       = GPIO_NUM_16;
    config.ethernet.emacRmiiRefClkPin     = GPIO_NUM_0;
    config.ethernet.emacRmiiClockExtInput = true;
    config.ethernet.emacAutoNegoTimeoutMs = 1500;
    config.ethernet.emacLinkCheckPeriodMs = 500;
#else
    config.ethernet.mode      = EthWiFiManager::EthernetMode::Spi;
    config.ethernet.spiModule = EthWiFiManager::SpiModule::W5500;
    config.ethernet.spiHost   = SPI2_HOST;
    config.ethernet.sckPin    = GPIO_NUM_13;
    config.ethernet.misoPin   = GPIO_NUM_12;
    config.ethernet.mosiPin   = GPIO_NUM_11;
    config.ethernet.csPin     = GPIO_NUM_14;
    config.ethernet.intPin    = GPIO_NUM_10;
    config.ethernet.resetPin  = GPIO_NUM_9;
#endif

    // The ESP32 is 192.168.7.1 and leases 192.168.7.2 to the peer.
    config.ethernet.dhcpServer(IPAddress(192, 168, 7, 1), IPAddress(255, 255, 255, 0));

    if (!network.begin(config))
    {
        Serial.println("begin() failed (DHCP server mode needs ESP-IDF >= 5.1)");
    }
}

void loop()
{
    static uint32_t lastPingMs = 0;
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();

    while (Serial.available() > 0)
    {
        const int c = Serial.read();
        if (c == 'r' || c == 'R')
        {
            Serial.println("[BOOT] Restart requested (ESP.restart())");
            Serial.flush();
            delay(100);
            ESP.restart();
        }
    }

    if (now - lastPingMs >= PING_INTERVAL_MS)
    {
        lastPingMs = now;
        pingPeer();
    }

#if defined(WIFI_SSID) && defined(WIFI_PASS)
    if (s_wifiGotIp && !s_ntpStarted)
    {
        s_ntpStarted = true;
        configTime(0, 0, "pool.ntp.org", "time.google.com");
        Serial.println("[NTP] Sync requested (pool.ntp.org, time.google.com)");
    }
#endif

    if (now - lastPrintMs >= 10000)
    {
        lastPrintMs = now;
        char utc[24] = "n/a";
#if defined(WIFI_SSID) && defined(WIFI_PASS)
        struct tm t;
        if (s_ntpStarted && getLocalTime(&t, 0))
        {
            strftime(utc, sizeof(utc), "%Y-%m-%d %H:%M:%S", &t);
        }
        else
        {
            strcpy(utc, "not synced");
        }
#endif
        Serial.printf("[STATUS] eth link=%s ip=%s peer=%s | active=%s | utc=%s\n",
                      network.ethernetLinkUp() ? "up" : "down",
                      network.getEthernetIP().toString().c_str(),
                      network.ethernetPeerIP().toString().c_str(),
                      network.activeInterfaceName(), utc);
    }
    delay(100);
}
