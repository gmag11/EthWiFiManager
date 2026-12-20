#include "EthWiFiManager.h"

#include <lwip/dns.h>
#include <lwip/ip4_addr.h>
#include <esp_idf_version.h>

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
// IDF 6 removed the chip-specific RMII PHY drivers: the generic IEEE 802.3
// driver handles LAN87xx, IP101, RTL8201, DP83848 and KSZ80xx (as Arduino's
// ETH.cpp does).
#define esp_eth_phy_new_lan87xx  esp_eth_phy_new_generic
#define esp_eth_phy_new_ip101    esp_eth_phy_new_generic
#define esp_eth_phy_new_rtl8201  esp_eth_phy_new_generic
#define esp_eth_phy_new_dp83848  esp_eth_phy_new_generic
#define esp_eth_phy_new_ksz80xx  esp_eth_phy_new_generic
#define esp_eth_phy_new_ksz8041  esp_eth_phy_new_generic
#define esp_eth_phy_new_ksz8081  esp_eth_phy_new_generic
#endif
#include <esp_netif_net_stack.h>
#include <lwip/netif.h>
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
#include <dhcpserver/dhcpserver.h>
#endif

EthWiFiManager *EthWiFiManager::s_instance = nullptr;

void EthWiFiManager::onEvent(EventCallback cb)
{
    m_eventCallback = std::move(cb);
}

void EthWiFiManager::fireEvent(Event event, IPAddress ip)
{
    if (m_eventCallback)
    {
        m_eventCallback(event, ip);
    }
}

/// Copy DNS servers stored in a netif's DHCP-populated table into lwIP's
/// global DNS slots.  lwIP's getaddrinfo() always queries the global slots,
/// so this must be refreshed every time the active (default-route) interface
/// changes — otherwise the global slots still point at the now-unreachable
/// DNS of the previous interface.
static void applyDnsFromNetif(esp_netif_t *netif)
{
    if (netif == nullptr)
        return;
    const esp_netif_dns_type_t types[2] = {ESP_NETIF_DNS_MAIN, ESP_NETIF_DNS_BACKUP};
    for (int i = 0; i < 2; i++)
    {
        esp_netif_dns_info_t info = {};
        if (esp_netif_get_dns_info(netif, types[i], &info) == ESP_OK &&
            info.ip.u_addr.ip4.addr != 0)
        {
            dns_setserver(static_cast<uint8_t>(i), reinterpret_cast<const ip_addr_t *>(&info.ip));
        }
    }
}

/// Establece la interfaz de red por defecto de forma compatible con ESP-IDF 4.x y 5.x.
/// esp_netif_set_default_netif() fue introducida en IDF 5.1; en versiones anteriores
/// se usa netif_set_default() de LwIP obteniendo el puntero interno con esp_netif_get_netif_impl().
static void setDefaultNetif(esp_netif_t *netif)
{
    if (netif == nullptr) return;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    esp_netif_set_default_netif(netif);
#else
    struct netif *lwip_netif = static_cast<struct netif *>(esp_netif_get_netif_impl(netif));
    if (lwip_netif != nullptr)
        netif_set_default(lwip_netif);
#endif
}

static esp_ip4_addr_t toEspIp4(const IPAddress &ip)
{
    esp_ip4_addr_t out = {};
    IP4_ADDR(&out, ip[0], ip[1], ip[2], ip[3]);
    return out;
}

/// Convert an Arduino IPAddress to a host-order integer (a.b.c.d -> 0xAABBCCDD).
static uint32_t ipToHost(const IPAddress &ip)
{
    return (static_cast<uint32_t>(ip[0]) << 24) | (static_cast<uint32_t>(ip[1]) << 16) |
           (static_cast<uint32_t>(ip[2]) << 8) | static_cast<uint32_t>(ip[3]);
}

static IPAddress ipFromHost(uint32_t host)
{
    return IPAddress((host >> 24) & 0xFF, (host >> 16) & 0xFF, (host >> 8) & 0xFF, host & 0xFF);
}

/// First address of the DHCP lease pool: the configured one, or server address + 1.
static IPAddress dhcpPoolStartOf(const EthWiFiManager::EthernetConfig &eth)
{
    if (eth.dhcpPoolStart != IPAddress((uint32_t)0))
    {
        return eth.dhcpPoolStart;
    }
    return ipFromHost(ipToHost(eth.localIP) + 1);
}

bool EthWiFiManager::begin(const Config &config)
{
    if (m_started)
    {
        return true;
    }

    m_config = config;
    if (m_config.logTag == nullptr)
    {
        m_config.logTag = "EthWiFiManager";
    }

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 1, 0)
    if (m_config.ethernet.dhcpServerEnabled)
    {
        ESP_LOGE(m_config.logTag, "Ethernet DHCP server mode requires ESP-IDF >= 5.1 (Arduino-ESP32 3.x)");
        return false;
    }
#endif

    s_instance = this;

    // Honour WiFiConfig::enabled before any event handler fires (e.g. during
    // initEthernet() a cable-absent board fires ETHERNET_EVENT_DISCONNECTED
    // synchronously, which would call startWiFi() before begin() returns and
    // before the caller can call disableWiFi()).
    m_wifiEnabled = m_config.wifi.enabled;

    if (!initCore())
    {
        return false;
    }

    if (!initWiFi())
    {
        return false;
    }

    if (m_config.ethernet.enabled)
    {
        bool ethernetOk = true;
#if ETHWIFI_INTERNAL_EMAC
        if (m_config.ethernet.mode == EthernetMode::Spi)
#endif
        {
            resetSpiModule();
            ethernetOk = probeSpiModule();
            if (!ethernetOk)
            {
                ESP_LOGW(m_config.logTag, "SPI Ethernet module not detected - Ethernet disabled, WiFi only");
                m_config.ethernet.enabled = false;
                fireEvent(Event::EthernetDisabled);
            }
        }

        if (m_wifiEnabled)
        {
            // Set the flag BEFORE calling initEthernet() / esp_eth_start().
            // ETH event handlers (ETHERNET_EVENT_START, ETHERNET_EVENT_DISCONNECTED)
            // fire on a higher-priority FreeRTOS task and can pre-empt begin()
            // *during* initEthernet().  Without this guard they would call
            // startWiFi() before begin() does, causing a duplicate WiFi.begin()
            // and ESP_ERR_WIFI_STATE errors.
            m_wifiFallbackActive = true;
        }

        if (ethernetOk && !initEthernet())
        {
            return false;
        }
    }

    if (m_wifiEnabled)
    {
        // Single, authoritative startWiFi() call for the whole boot sequence.
        // m_wifiFallbackActive is already set above when ETH is enabled,
        // so ETH event handlers will not try to start WiFi a second time.
        startWiFi();
    }
    ESP_LOGI(m_config.logTag, "Manager started (ethernet=%s, wifi=%s)",
             m_config.ethernet.enabled ? "enabled" : "disabled",
             m_wifiEnabled ? "enabled" : "disabled");
    m_started = true;
    return true;
}

#if defined(ETHWIFI_AP_ROUTER)
bool EthWiFiManager::beginApRouter(const ApRouterConfig &config)
{
    if (m_started)
    {
        return true;
    }

    if (config.ethernet.dhcpServerEnabled)
    {
        const char *tag = (config.logTag != nullptr) ? config.logTag : "EthWiFiManager";
        ESP_LOGE(tag, "Ethernet DHCP server mode cannot be used for the AP-Router upstream");
        return false;
    }

    m_apRouterConfig = config;
    m_config.logTag = (config.logTag != nullptr) ? config.logTag : "EthWiFiManager";
    m_config.ethernet = config.ethernet;
    s_instance = this;
    m_apRouterMode = true;

    if (!initCore())
    {
        return false;
    }

    if (m_config.ethernet.enabled)
    {
        bool ethernetOk = true;
#if ETHWIFI_INTERNAL_EMAC
        if (m_config.ethernet.mode == EthernetMode::Spi)
#endif
        {
            resetSpiModule();
            ethernetOk = probeSpiModule();
            if (!ethernetOk)
            {
                ESP_LOGW(m_config.logTag, "SPI Ethernet module not detected - Ethernet disabled");
                m_config.ethernet.enabled = false;
                fireEvent(Event::EthernetDisabled);
            }
        }

        if (ethernetOk && !initEthernet())
        {
            return false;
        }
    }

    if (!initApRouter())
    {
        return false;
    }

    ESP_LOGI(m_config.logTag, "AP Router started (ethernet=%s)", m_config.ethernet.enabled ? "enabled" : "disabled");
    m_started = true;
    return true;
}
#endif // ETHWIFI_AP_ROUTER

wl_status_t EthWiFiManager::status() const
{
    if (ethIsRoute())
    {
        return WL_CONNECTED;
    }
    return WiFi.status();
}

IPAddress EthWiFiManager::localIP() const
{
    esp_netif_ip_info_t info = {};
    esp_netif_t *netif = nullptr;

    if (ethIsRoute() && m_ethNetif != nullptr)
    {
        netif = m_ethNetif;
    }
    else
    {
        netif = wifiNetif();
    }

    if (netif != nullptr && esp_netif_get_ip_info(netif, &info) == ESP_OK)
    {
        return IPAddress(info.ip.addr);
    }

    return IPAddress((uint32_t)0);
}

IPAddress EthWiFiManager::gatewayIP() const
{
    esp_netif_ip_info_t info = {};
    esp_netif_t *netif = nullptr;

    if (ethIsRoute() && m_ethNetif != nullptr)
    {
        netif = m_ethNetif;
    }
    else
    {
        netif = wifiNetif();
    }

    if (netif != nullptr && esp_netif_get_ip_info(netif, &info) == ESP_OK)
    {
        return IPAddress(info.gw.addr);
    }

    return IPAddress((uint32_t)0);
}

IPAddress EthWiFiManager::subnetMask() const
{
    esp_netif_ip_info_t info = {};
    esp_netif_t *netif = nullptr;

    if (ethIsRoute() && m_ethNetif != nullptr)
    {
        netif = m_ethNetif;
    }
    else
    {
        netif = wifiNetif();
    }

    if (netif != nullptr && esp_netif_get_ip_info(netif, &info) == ESP_OK)
    {
        return IPAddress(info.netmask.addr);
    }

    return IPAddress((uint32_t)0);
}

int32_t EthWiFiManager::RSSI() const
{
    return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
}

bool EthWiFiManager::ethernetLinkUp() const
{
    return m_ethLinkUp;
}

bool EthWiFiManager::ethernetHasIP() const
{
    return m_ethHasIp;
}

IPAddress EthWiFiManager::ethernetPeerIP() const
{
    const auto &eth = m_config.ethernet;
    if (!eth.dhcpServerEnabled)
    {
        return IPAddress((uint32_t)0);
    }
    const uint32_t peer = m_ethPeerIp;
    if (peer != 0)
    {
        return IPAddress(peer);
    }
    // Nothing leased yet. With a single-address pool the peer can only get that address
    // (this also covers an ESP32 reboot while the peer keeps its previous lease).
    if (eth.dhcpPoolSize <= 1)
    {
        return dhcpPoolStartOf(eth);
    }
    return IPAddress((uint32_t)0);
}

bool EthWiFiManager::isEthernetEnabled() const
{
    return m_ethHandle != nullptr;
}

bool EthWiFiManager::isWiFiEnabled() const
{
    return m_wifiEnabled;
}

EthWiFiManager::ActiveInterface EthWiFiManager::activeInterface() const
{
    if (ethIsRoute())
    {
        return ActiveInterface::Ethernet;
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        return ActiveInterface::WiFi;
    }

    return ActiveInterface::None;
}

const char *EthWiFiManager::activeInterfaceName() const
{
    switch (activeInterface())
    {
    case ActiveInterface::Ethernet:
        return "Ethernet";
    case ActiveInterface::WiFi:
        return "WiFi";
    default:
        return "None";
    }
}

// ── Dynamic control ──────────────────────────────────────────────────────────────────

bool EthWiFiManager::enableEthernet()
{
    if (!m_started)
    {
        ESP_LOGW(m_config.logTag, "enableEthernet: call begin() first");
        return false;
    }

    if (m_ethHandle != nullptr)
    {
        // Driver already installed — just (re)start it.
        esp_err_t err = esp_eth_start(m_ethHandle);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "enableEthernet: esp_eth_start failed: %s", esp_err_to_name(err));
            return false;
        }
        ESP_LOGI(m_config.logTag, "[ETH] Re-enabled (driver restarted)");
        return true;
    }

    // Driver not yet installed: probe + full init.
    m_config.ethernet.enabled = true;
    bool ethernetOk = true;
#if ETHWIFI_INTERNAL_EMAC
    if (m_config.ethernet.mode == EthernetMode::Spi)
#endif
    {
        resetSpiModule();
        ethernetOk = probeSpiModule();
        if (!ethernetOk)
        {
            ESP_LOGW(m_config.logTag, "enableEthernet: SPI module not detected");
            m_config.ethernet.enabled = false;
            fireEvent(Event::EthernetDisabled);
            return false;
        }
    }
    return initEthernet();
}

bool EthWiFiManager::disableEthernet()
{
    if (!m_started || m_ethHandle == nullptr)
    {
        ESP_LOGW(m_config.logTag, "disableEthernet: Ethernet not running");
        return false;
    }

    esp_err_t err = esp_eth_stop(m_ethHandle);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "disableEthernet: esp_eth_stop failed: %s", esp_err_to_name(err));
        return false;
    }

    // In DHCP server mode Ethernet is a local-only link: the active route is not
    // affected, so there is no InterfaceChanged event and no WiFi fallback.
    const bool hadRoute = ethIsRoute();
    m_ethLinkUp = false;
    m_ethHasIp  = false;
    ESP_LOGI(m_config.logTag, "[ETH] Disabled by user");
    fireEvent(Event::EthLinkDown);
    if (hadRoute)
    {
        fireEvent(Event::InterfaceChanged);
    }

    if (m_wifiEnabled && !m_config.ethernet.dhcpServerEnabled)
    {
        startWiFi();
    }
    return true;
}

bool EthWiFiManager::enableWiFi(const WiFiConfig &cfg)
{
    if (!m_started)
    {
        ESP_LOGW(m_config.logTag, "enableWiFi: call begin() first");
        return false;
    }

    m_config.wifi  = cfg;
    m_wifiEnabled  = true;
    WiFi.setAutoReconnect(cfg.autoReconnect);
    startWiFi();
    ESP_LOGI(m_config.logTag, "[WiFi] STA enabled: ssid=%s", cfg.ssid != nullptr ? cfg.ssid : "<null>");
    return true;
}

bool EthWiFiManager::disableWiFi()
{
    if (!m_started)
    {
        ESP_LOGW(m_config.logTag, "disableWiFi: call begin() first");
        return false;
    }

    m_wifiEnabled = false;
    stopWiFi();
    ESP_LOGI(m_config.logTag, "[WiFi] STA disabled by user");
    return true;
}

bool EthWiFiManager::enableAP(const ApConfig &cfg)
{
    if (!m_started)
    {
        ESP_LOGW(m_config.logTag, "enableAP: call begin() first");
        return false;
    }

    m_apConfig = cfg;

    // If STA is connected use its channel to avoid dual-channel conflicts.
    uint8_t channel = cfg.channel;
    if (WiFi.status() == WL_CONNECTED)
    {
        channel = static_cast<uint8_t>(WiFi.channel());
        if (channel != cfg.channel)
        {
            ESP_LOGI(m_config.logTag, "[AP] STA active — forcing AP channel %u (ignoring requested %u)",
                     channel, cfg.channel);
        }
    }

    if (!WiFi.softAPConfig(cfg.localIP, cfg.gateway, cfg.subnet))
    {
        ESP_LOGE(m_config.logTag, "[AP] softAPConfig failed");
        return false;
    }

    // Apply bandwidth before starting AP.
    esp_wifi_set_bandwidth(WIFI_IF_AP, cfg.bandwidth);

    const bool hasPwd = (cfg.password != nullptr && strlen(cfg.password) >= 8);
    const bool ok = WiFi.softAP(
        cfg.ssid,
        hasPwd ? cfg.password : nullptr,
        channel,
        0,
        cfg.maxConnections);

    if (!ok)
    {
        ESP_LOGE(m_config.logTag, "[AP] WiFi.softAP failed");
        return false;
    }

    m_apActive = true;
    ESP_LOGI(m_config.logTag, "[AP] Started: SSID=%s ch=%u bw=%s auth=%s IP=%s",
             cfg.ssid, channel,
             cfg.bandwidth == EWM_WIFI_BW_40 ? "HT40" : "HT20",
             hasPwd ? "WPA2-PSK" : "open",
             cfg.localIP.toString().c_str());
    return true;
}

bool EthWiFiManager::disableAP()
{
    if (!m_apActive)
    {
        return true; // nothing to do
    }

    WiFi.softAPdisconnect(true); // true = also disable the AP interface
    m_apActive = false;
    ESP_LOGI(m_config.logTag, "[AP] Stopped by user");
    return true;
}

bool EthWiFiManager::isAPActive() const
{
    return m_apActive;
}

// ── Unified status ────────────────────────────────────────────────────────────

bool EthWiFiManager::isConnected() const
{
    return ethIsRoute() || (WiFi.status() == WL_CONNECTED);
}

IPAddress EthWiFiManager::apLocalIP() const
{
    if (!m_apActive)
    {
        return IPAddress((uint32_t)0);
    }
    esp_netif_t *apNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (apNetif != nullptr)
    {
        esp_netif_ip_info_t info = {};
        if (esp_netif_get_ip_info(apNetif, &info) == ESP_OK)
        {
            return IPAddress(info.ip.addr);
        }
    }
    // Fallback to the configured value when the netif is not yet up.
    return m_apConfig.localIP;
}

IPAddress EthWiFiManager::getEthernetIP() const
{
    if (m_ethNetif == nullptr)
    {
        return IPAddress((uint32_t)0);
    }
    esp_netif_ip_info_t info = {};
    if (esp_netif_get_ip_info(m_ethNetif, &info) == ESP_OK)
    {
        return IPAddress(info.ip.addr);
    }
    return IPAddress((uint32_t)0);
}

IPAddress EthWiFiManager::getWiFiIP() const
{
    esp_netif_t *netif = wifiNetif();
    if (netif == nullptr)
    {
        return IPAddress((uint32_t)0);
    }
    esp_netif_ip_info_t info = {};
    if (esp_netif_get_ip_info(netif, &info) == ESP_OK)
    {
        return IPAddress(info.ip.addr);
    }
    return IPAddress((uint32_t)0);
}

// ── WiFi scan API ─────────────────────────────────────────────────────────────

int16_t EthWiFiManager::scanNetworks(bool async, bool show_hidden, bool passive,
                                     uint32_t max_ms_per_chan, uint8_t channel)
{
    return WiFi.scanNetworks(async, show_hidden, passive, max_ms_per_chan, channel);
}

int16_t EthWiFiManager::scanComplete() const
{
    return WiFi.scanComplete();
}

void EthWiFiManager::scanDelete()
{
    WiFi.scanDelete();
}

String EthWiFiManager::scannedSSID(uint8_t i) const
{
    return WiFi.SSID(i);
}

int32_t EthWiFiManager::scannedRSSI(uint8_t i) const
{
    return WiFi.RSSI(i);
}

wifi_auth_mode_t EthWiFiManager::scannedEncryptionType(uint8_t i) const
{
    return WiFi.encryptionType(i);
}

int32_t EthWiFiManager::scannedChannel(uint8_t i) const
{
    return WiFi.channel(i);
}

// ── Credential management ─────────────────────────────────────────────────────

void EthWiFiManager::setWiFiCredentials(const char *ssid, const char *password)
{
    m_config.wifi.ssid     = ssid;
    m_config.wifi.password = password;
    ESP_LOGI(m_config.logTag, "[WiFi] Credentials updated (ssid=%s) — call reconnect() to apply",
             ssid != nullptr ? ssid : "<null>");
}

bool EthWiFiManager::reconnect()
{
    if (!m_started)
    {
        ESP_LOGW(m_config.logTag, "reconnect: call begin() first");
        return false;
    }

    if (!m_wifiEnabled)
    {
        ESP_LOGW(m_config.logTag, "reconnect: WiFi is disabled, call enableWiFi() first");
        return false;
    }

    ESP_LOGI(m_config.logTag, "[WiFi] Forcing reconnect (ssid=%s)",
             m_config.wifi.ssid != nullptr ? m_config.wifi.ssid : "<null>");
    // Disconnect without touching m_wifiEnabled so the STA_DISCONNECTED handler
    // does not fire a "WiFi disabled" path and observers see a normal reconnect.
    WiFi.disconnect(false, false);
    startWiFi();
    return true;
}

bool EthWiFiManager::initCore()
{
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(m_config.logTag, "esp_event_loop_create_default failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(m_config.logTag, "esp_netif_init failed: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

bool EthWiFiManager::initWiFi()
{
    WiFi.mode(WIFI_STA);

    if (!m_eventsRegistered)
    {
        esp_err_t err;
        err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &EthWiFiManager::wifiEventThunk, this);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "register WIFI_EVENT failed: %s", esp_err_to_name(err));
            return false;
        }

        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &EthWiFiManager::ipEventThunk, this);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "register IP_EVENT_STA_GOT_IP failed: %s", esp_err_to_name(err));
            return false;
        }

        err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, &EthWiFiManager::ipEventThunk, this);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "register IP_EVENT_STA_LOST_IP failed: %s", esp_err_to_name(err));
            return false;
        }

        m_eventsRegistered = true;
    }

    return true;
}

#if defined(ETHWIFI_AP_ROUTER)
bool EthWiFiManager::initApRouter()
{
    const auto &cfg = m_apRouterConfig;

    // Configure AP IP addressing and DHCP server range before starting the AP.
    // softAPConfig stops/restarts the DHCP server with the new address range.
    if (!WiFi.softAPConfig(cfg.apLocalIP, cfg.apGateway, cfg.apSubnet))
    {
        ESP_LOGE(m_config.logTag, "[AP] softAPConfig failed");
        return false;
    }

    // Start the WiFi AP (initialises the WiFi driver, sets AP mode, applies config).
    const bool hasPassword = (cfg.apPassword != nullptr && strlen(cfg.apPassword) >= 8);
    const bool started = WiFi.softAP(
        cfg.apSsid,
        hasPassword ? cfg.apPassword : nullptr,
        cfg.apChannel,
        0,                      // ssid_hidden = 0 (broadcast)
        cfg.apMaxConnections);

    if (!started)
    {
        ESP_LOGE(m_config.logTag, "[AP] WiFi.softAP failed");
        return false;
    }

    m_apNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");

    esp_ip4_addr_t apIp = toEspIp4(cfg.apLocalIP);
    ESP_LOGI(m_config.logTag, "[AP] Started: SSID=%s IP=" IPSTR " auth=%s",
             cfg.apSsid, IP2STR(&apIp), hasPassword ? "WPA2-PSK" : "open");

#if defined(CONFIG_LWIP_IPV4_NAPT) && CONFIG_LWIP_IPV4_NAPT
    // ip_napt_enable modifies lwIP internal timers — must hold the TCPIP core lock.
    LOCK_TCPIP_CORE();
    ip_napt_enable(apIp.addr, 1);
    UNLOCK_TCPIP_CORE();
    ESP_LOGI(m_config.logTag, "[AP] NAPT enabled — AP clients routed via Ethernet IP");
#else
    ESP_LOGW(m_config.logTag,
             "[AP] NAPT not available — add CONFIG_LWIP_IP_FORWARD=y and "
             "CONFIG_LWIP_IPV4_NAPT=y to sdkconfig (or board_build.cmake_extra_args)");
#endif

    startDnsProxy();
    return true;
}

void EthWiFiManager::updateApDns()
{
    if (m_ethNetif == nullptr)
    {
        return;
    }

    esp_netif_dns_info_t dns = {};
    if (esp_netif_get_dns_info(m_ethNetif, ESP_NETIF_DNS_MAIN, &dns) != ESP_OK ||
        dns.ip.u_addr.ip4.addr == 0)
    {
        ESP_LOGW(m_config.logTag, "[AP] Ethernet DNS not available — keeping fallback DNS");
        return;
    }

    m_upstreamDns = dns.ip.u_addr.ip4.addr;
    ESP_LOGI(m_config.logTag, "[AP] Upstream DNS updated to " IPSTR " (from Ethernet)",
             IP2STR(&dns.ip.u_addr.ip4));
}

// ── DNS proxy ─────────────────────────────────────────────────────────────────

void EthWiFiManager::startDnsProxy()
{
    if (m_dnsProxyTask != nullptr)
    {
        return; // already running
    }

    // Seed upstream DNS from the configured fallback so queries work
    // immediately, before Ethernet comes up.
    if (m_apRouterConfig.apFallbackDns != IPAddress((uint32_t)0))
    {
        m_upstreamDns = toEspIp4(m_apRouterConfig.apFallbackDns).addr;
    }

    xTaskCreate(dnsProxyTaskThunk, "dns_proxy", 4096, this, 5, &m_dnsProxyTask);
    ESP_LOGI(m_config.logTag, "[DNS] Proxy started (fallback upstream: " IPSTR ")",
             IP2STR((ip4_addr_t *)&m_upstreamDns));
}

void EthWiFiManager::stopDnsProxy()
{
    if (m_dnsProxyTask == nullptr)
    {
        return;
    }
    xTaskNotifyGive(m_dnsProxyTask);
    // Give the task a moment to exit cleanly; it will set m_dnsProxyTask = nullptr.
    for (int i = 0; i < 20 && m_dnsProxyTask != nullptr; ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void EthWiFiManager::dnsProxyTaskThunk(void *arg)
{
    static_cast<EthWiFiManager *>(arg)->dnsProxyLoop();
    // Clear handle so startDnsProxy() can be called again if needed.
    static_cast<EthWiFiManager *>(arg)->m_dnsProxyTask = nullptr;
    vTaskDelete(nullptr);
}

void EthWiFiManager::dnsProxyLoop()
{
    // --- listen socket ---------------------------------------------------
    int listenSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (listenSock < 0)
    {
        ESP_LOGE(m_config.logTag, "[DNS] socket() failed: errno %d", errno);
        return;
    }
    int flag = 1;
    setsockopt(listenSock, SOL_SOCKET, SO_REUSEADDR, &flag, sizeof(flag));
    fcntl(listenSock, F_SETFL, O_NONBLOCK);

    struct sockaddr_in bindAddr = {};
    bindAddr.sin_family      = AF_INET;
    bindAddr.sin_port        = htons(DNS_PROXY_PORT);
    bindAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(listenSock, (struct sockaddr *)&bindAddr, sizeof(bindAddr)) < 0)
    {
        ESP_LOGE(m_config.logTag, "[DNS] bind() failed: errno %d", errno);
        close(listenSock);
        return;
    }
    ESP_LOGI(m_config.logTag, "[DNS] Forwarder listening on port %d", DNS_PROXY_PORT);

    // --- pending-query table ---------------------------------------------
    struct PendingEntry
    {
        int             upSock;
        struct sockaddr_in client;
        uint32_t        expireMs;
        bool            active;
    };
    PendingEntry table[DNS_PROXY_PENDING] = {};

    static constexpr int DNS_BUF = 512;
    uint8_t buf[DNS_BUF];

    // --- main loop -------------------------------------------------------
    while (ulTaskNotifyTake(pdTRUE, 0) == 0)
    {
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(listenSock, &readSet);
        int maxFd = listenSock;

        // Reap timed-out entries; add active ones to select set.
        uint32_t now = millis();
        for (int i = 0; i < DNS_PROXY_PENDING; ++i)
        {
            if (!table[i].active) continue;
            if ((int32_t)(now - table[i].expireMs) >= 0)
            {
                close(table[i].upSock);
                table[i].active = false;
                continue;
            }
            FD_SET(table[i].upSock, &readSet);
            if (table[i].upSock > maxFd) maxFd = table[i].upSock;
        }

        struct timeval tv = {0, 100000}; // 100 ms
        if (select(maxFd + 1, &readSet, nullptr, nullptr, &tv) <= 0) continue;

        // Handle upstream responses.
        for (int i = 0; i < DNS_PROXY_PENDING; ++i)
        {
            if (!table[i].active || !FD_ISSET(table[i].upSock, &readSet)) continue;
            int len = recv(table[i].upSock, buf, DNS_BUF, 0);
            if (len > 0)
            {
                sendto(listenSock, buf, len, 0,
                       (struct sockaddr *)&table[i].client, sizeof(table[i].client));
            }
            close(table[i].upSock);
            table[i].active = false;
        }

        // Handle new client queries.
        if (!FD_ISSET(listenSock, &readSet)) continue;
        struct sockaddr_in clientAddr = {};
        socklen_t clientLen = sizeof(clientAddr);
        int len = recvfrom(listenSock, buf, DNS_BUF, 0,
                           (struct sockaddr *)&clientAddr, &clientLen);
        if (len <= 0) continue;

        uint32_t upstream = m_upstreamDns;
        if (upstream == 0)
        {
            ESP_LOGD(m_config.logTag, "[DNS] Query received but no upstream DNS yet — dropped");
            continue;
        }

        // Find a free slot.
        int slot = -1;
        for (int i = 0; i < DNS_PROXY_PENDING; ++i)
        {
            if (!table[i].active) { slot = i; break; }
        }
        if (slot < 0)
        {
            ESP_LOGW(m_config.logTag, "[DNS] Proxy table full — query dropped");
            continue;
        }

        int upSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (upSock < 0) continue;
        fcntl(upSock, F_SETFL, O_NONBLOCK);

        struct sockaddr_in upAddr = {};
        upAddr.sin_family      = AF_INET;
        upAddr.sin_port        = htons(53);
        upAddr.sin_addr.s_addr = upstream;

        if (sendto(upSock, buf, len, 0,
                   (struct sockaddr *)&upAddr, sizeof(upAddr)) < 0)
        {
            close(upSock);
            continue;
        }

        table[slot] = {upSock, clientAddr, millis() + DNS_PROXY_TIMEOUT, true};
    }

    // Cleanup.
    for (int i = 0; i < DNS_PROXY_PENDING; ++i)
    {
        if (table[i].active) close(table[i].upSock);
    }
    close(listenSock);
    ESP_LOGI(m_config.logTag, "[DNS] Forwarder stopped");
}
#endif // ETHWIFI_AP_ROUTER

void EthWiFiManager::resetSpiModule()
{
    const gpio_num_t pin = m_config.ethernet.resetPin;
    if (pin == GPIO_NUM_NC)
    {
        return;
    }

    // The W5500 needs RST low for >= 500 us and about 1 ms for its PLL to lock.
    // The ESP-IDF PHY driver only holds the pin low for 100 us, so reset it here
    // with margin before the probe (the driver is not installed yet at that point).
    ESP_LOGI(m_config.logTag, "[ETH] Hardware reset of SPI module (GPIO%d)", static_cast<int>(pin));
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
    delayMicroseconds(1000);
    gpio_set_level(pin, 1);
    delay(10);
}

bool EthWiFiManager::probeSpiModule()
{
    const auto &eth = m_config.ethernet;

    spi_bus_config_t busCfg = {};
    busCfg.mosi_io_num = eth.mosiPin;
    busCfg.miso_io_num = eth.misoPin;
    busCfg.sclk_io_num = eth.sckPin;
    busCfg.quadwp_io_num = GPIO_NUM_NC;
    busCfg.quadhd_io_num = GPIO_NUM_NC;

    esp_err_t err = spi_bus_initialize(eth.spiHost, &busCfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGW(m_config.logTag, "SPI probe: spi_bus_initialize failed: %s", esp_err_to_name(err));
        return false;
    }
    // ESP_ERR_INVALID_STATE means somebody else already initialised the bus: it is
    // theirs, so the probe must leave it initialised when it is done.
    const bool ownsBus = (err == ESP_OK);

    // Probe uses raw bytes (no command/address phase separation) so all chips can be read uniformly
    spi_device_interface_config_t devCfg = {};
    devCfg.clock_speed_hz = eth.spiClockHz;
    devCfg.mode = 0;
    devCfg.spics_io_num = eth.csPin;
    devCfg.queue_size = 1;

    spi_device_handle_t dev;
    err = spi_bus_add_device(eth.spiHost, &devCfg, &dev);
    if (err != ESP_OK)
    {
        ESP_LOGW(m_config.logTag, "SPI probe: spi_bus_add_device failed: %s", esp_err_to_name(err));
        if (ownsBus)
        {
            spi_bus_free(eth.spiHost);
        }
        return false;
    }

    uint8_t tx[4] = {};
    uint8_t rx[4] = {};
    bool found = false;

    spi_transaction_t t = {};
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    switch (eth.spiModule)
    {
#if ETHWIFI_DM9051
    case SpiModule::DM9051:
        // Read PIDL register (0x28). DM9051 SPI frame: bit7=R/W, bits[6:0]=addr
        // Read command: 0x80 | 0x28 = 0xA8. Response: rx[1] = PIDL (expected 0x51)
        tx[0] = 0xA8;
        t.length = 16;
        spi_device_acquire_bus(dev, portMAX_DELAY);
        err = spi_device_transmit(dev, &t);
        spi_device_release_bus(dev);
        if (err == ESP_OK)
        {
            found = (rx[1] == 0x51);
            ESP_LOGI(m_config.logTag, "DM9051 probe: PIDL=0x%02X -> %s", rx[1], found ? "found" : "not found");
        }
        break;
#endif // ETHWIFI_DM9051
#if ETHWIFI_KSZ8851SNL
    case SpiModule::KSZ8851SNL:
        // Read CIDER register (0xC0): 16-bit header = SOP(read)=0b10 | BE=0b1111 | addr=0xC0>>2=0x30
        // Header = 0b10_1111_0011_0000_00 = 0xBCC0
        // Expected CIDER = 0x8872: rx[2]=0x88, rx[3]=0x72 (or rev variant 0x7x)
        tx[0] = 0xBC; tx[1] = 0xC0;
        t.length = 32;
        spi_device_acquire_bus(dev, portMAX_DELAY);
        err = spi_device_transmit(dev, &t);
        spi_device_release_bus(dev);
        if (err == ESP_OK)
        {
            found = (rx[2] == 0x88 && (rx[3] & 0xF0) == 0x70);
            ESP_LOGI(m_config.logTag, "KSZ8851SNL probe: CIDER=0x%02X%02X -> %s",
                     rx[2], rx[3], found ? "found" : "not found");
        }
        break;
#endif // ETHWIFI_KSZ8851SNL
#if ETHWIFI_W5500
    case SpiModule::W5500:
        // Read VERSIONR: address 0x0039, common block (BSB=0), read (RWB=0), VDM → control=0x00
        // Expected value: 0x04
        tx[0] = 0x00; tx[1] = 0x39; tx[2] = 0x00; tx[3] = 0x00;
        t.length = 32;
        spi_device_acquire_bus(dev, portMAX_DELAY);
        err = spi_device_transmit(dev, &t);
        spi_device_release_bus(dev);
        if (err == ESP_OK)
        {
            found = (rx[3] == 0x04);
            ESP_LOGI(m_config.logTag, "W5500 probe: VERSIONR=0x%02X -> %s", rx[3], found ? "found" : "not found");
        }
        break;
#endif // ETHWIFI_W5500
    default:
        ESP_LOGE(m_config.logTag, "Selected SPI module is not compiled in (check ETHWIFI_NO_* build flags)");
        break;
    }

    if (err != ESP_OK)
    {
        ESP_LOGW(m_config.logTag, "SPI probe: transmit failed: %s", esp_err_to_name(err));
    }

    spi_bus_remove_device(dev);
    if (ownsBus)
    {
        spi_bus_free(eth.spiHost);
    }
    return found;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
/// Sets the lease range and the offered options of the DHCP server of m_ethNetif.
/// Must run before esp_eth_start(). The server itself is started by ESP-IDF when the
/// netif is started (the netif has ESP_NETIF_FLAG_AUTOUP).
bool EthWiFiManager::configureDhcpServer()
{
    const auto &eth = m_config.ethernet;

    // The options can only be changed while the server is stopped.
    esp_err_t err = esp_netif_dhcps_stop(m_ethNetif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED)
    {
        ESP_LOGE(m_config.logTag, "[ETH] esp_netif_dhcps_stop failed: %s", esp_err_to_name(err));
        return false;
    }

    const uint32_t startHost = ipToHost(dhcpPoolStartOf(eth));
    uint32_t size = eth.dhcpPoolSize;
    if (size < 2)
    {
        // esp_netif_dhcps_option() rejects a pool whose start equals its end, so a
        // single-address pool is handed over as {start, start + 1}. A single peer
        // always receives the first address.
        size = 2;
    }
    const uint32_t endHost = startHost + size - 1;

    dhcps_lease_t lease = {};
    lease.enable = true;
    lease.start_ip.addr = toEspIp4(ipFromHost(startHost)).addr;
    lease.end_ip.addr = toEspIp4(ipFromHost(endHost)).addr;
    err = esp_netif_dhcps_option(m_ethNetif, ESP_NETIF_OP_SET, ESP_NETIF_REQUESTED_IP_ADDRESS,
                                 &lease, sizeof(lease));
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag,
                 "[ETH] DHCP server: invalid lease pool %s..%s for server %s/%s: %s",
                 ipFromHost(startHost).toString().c_str(), ipFromHost(endHost).toString().c_str(),
                 eth.localIP.toString().c_str(), eth.subnet.toString().c_str(), esp_err_to_name(err));
        return false;
    }

    // Local link only: offer neither a router (gateway) nor DNS servers.
    uint8_t offer = 0;
    err = esp_netif_dhcps_option(m_ethNetif, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS,
                                 &offer, sizeof(offer));
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "[ETH] DHCP server: disabling router option failed: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_netif_dhcps_option(m_ethNetif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER,
                                 &offer, sizeof(offer));
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "[ETH] DHCP server: disabling DNS option failed: %s", esp_err_to_name(err));
        return false;
    }

    // esp_netif_dhcps_stop() left the server in the STOPPED state, in which
    // esp_netif_start() would not start it. While the netif is not up yet this call only
    // re-arms it (state INIT), so ESP-IDF starts the server together with the netif.
    err = esp_netif_dhcps_start(m_ethNetif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED)
    {
        ESP_LOGE(m_config.logTag, "[ETH] esp_netif_dhcps_start failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(m_config.logTag, "[ETH] DHCP server: " IPSTR "/%s pool %s..%s (no router, no DNS)",
             IP2STR(&m_ethServerIpInfo.ip), eth.subnet.toString().c_str(),
             ipFromHost(startHost).toString().c_str(), ipFromHost(endHost).toString().c_str());
    return true;
}
#endif // ESP_IDF_VERSION >= 5.1

/// Releases, in reverse order, everything initEthernet() may have created. Every
/// step checks that its resource exists, so it is safe after a partial initialisation
/// and when called more than once.
void EthWiFiManager::teardownEthernet()
{
    bool driverReleased = true;
    bool macDeleted = false;

    if (m_ethHandle != nullptr)
    {
        esp_eth_stop(m_ethHandle); // error ignored: it fails when the driver is not started
    }

    if (m_ethGlue != nullptr)
    {
        esp_eth_del_netif_glue(m_ethGlue);
        m_ethGlue = nullptr;
    }

    if (m_ethHandle != nullptr)
    {
        const esp_err_t err = esp_eth_driver_uninstall(m_ethHandle);
        if (err != ESP_OK)
        {
            // Still referenced: freeing MAC/PHY now would leave the driver with dangling pointers.
            ESP_LOGE(m_config.logTag, "esp_eth_driver_uninstall failed: %s (MAC/PHY objects are leaked)",
                     esp_err_to_name(err));
            driverReleased = false;
        }
        m_ethHandle = nullptr;
    }

    // esp_eth_driver_uninstall() only deinitialises the MAC and the PHY; deleting them
    // is up to us, both after an uninstall and when the driver was never installed.
    if (driverReleased)
    {
        if (m_ethMac != nullptr)
        {
            m_ethMac->del(m_ethMac);
            macDeleted = true;
        }
        if (m_ethPhy != nullptr)
        {
            m_ethPhy->del(m_ethPhy);
        }
    }
    m_ethMac = nullptr;
    m_ethPhy = nullptr;
    (void)macDeleted; // only read on IDF 4.x with KSZ8851SNL compiled in

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
    // IDF 4.x: the library attached the SPI device itself. The KSZ8851SNL MAC driver removes
    // it in del(); the W5500 and DM9051 drivers do not, and when the MAC was never created
    // nobody else will. It must go before spi_bus_free(), which fails while a device is attached.
    if (m_ethSpiDev != nullptr && driverReleased)
    {
#if ETHWIFI_KSZ8851SNL
        const bool removedByDriver = macDeleted && m_config.ethernet.spiModule == SpiModule::KSZ8851SNL;
#else
        const bool removedByDriver = false;
#endif
        if (!removedByDriver)
        {
            spi_bus_remove_device(m_ethSpiDev);
        }
        m_ethSpiDev = nullptr;
    }
#endif

    if (m_ethEventInst != nullptr)
    {
        esp_event_handler_instance_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, m_ethEventInst);
        m_ethEventInst = nullptr;
    }
    if (m_ipGotInst != nullptr)
    {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_ETH_GOT_IP, m_ipGotInst);
        m_ipGotInst = nullptr;
    }
    if (m_ipLostInst != nullptr)
    {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_ETH_LOST_IP, m_ipLostInst);
        m_ipLostInst = nullptr;
    }
    if (m_ipApAssignedInst != nullptr)
    {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED, m_ipApAssignedInst);
        m_ipApAssignedInst = nullptr;
    }

    if (m_ethNetif != nullptr)
    {
        esp_netif_destroy(m_ethNetif);
        m_ethNetif = nullptr;
    }

    if (m_ethOwnsSpiBus)
    {
        spi_bus_free(m_config.ethernet.spiHost);
        m_ethOwnsSpiBus = false;
    }

    m_ethLinkUp = false;
    m_ethHasIp = false;
}

bool EthWiFiManager::initEthernet()
{
    // Every failure below goes through fail(): it releases whatever was created so far,
    // so enableEthernet() can retry from a clean state.
    const auto fail = [this]() {
        teardownEthernet();
        return false;
    };

    const bool dhcpServerMode = m_config.ethernet.dhcpServerEnabled;
    const bool staticIp = !m_config.ethernet.useDhcp && !dhcpServerMode;
    m_ethPeerIp = 0;

    // ---- Network interface ----
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    if (dhcpServerMode)
    {
        // Local-link variant of the default Ethernet netif: DHCP server instead of
        // DHCP client, no IP events, lowest route priority (never the default route).
        // AUTOUP brings the netif up when it is started, which is what makes ESP-IDF
        // start the DHCP server (esp_netif_up() on link-up does not start it).
        m_ethServerIpInfo = {};
        m_ethServerIpInfo.ip = toEspIp4(m_config.ethernet.localIP);
        m_ethServerIpInfo.netmask = toEspIp4(m_config.ethernet.subnet);

        esp_netif_inherent_config_t base = *ESP_NETIF_BASE_DEFAULT_ETH;
        base.flags = static_cast<esp_netif_flags_t>(ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP);
        base.ip_info = &m_ethServerIpInfo;
        base.get_ip_event = 0;
        base.lost_ip_event = 0;
        base.route_prio = 1;

        esp_netif_config_t serverNetifCfg = ESP_NETIF_DEFAULT_ETH();
        serverNetifCfg.base = &base;
        m_ethNetif = esp_netif_new(&serverNetifCfg);
    }
    else
#endif
    {
        esp_netif_config_t netifCfg = ESP_NETIF_DEFAULT_ETH();
        m_ethNetif = esp_netif_new(&netifCfg);
    }
    if (m_ethNetif == nullptr)
    {
        ESP_LOGE(m_config.logTag, "esp_netif_new for ethernet failed");
        return fail();
    }

    // ---- Event handlers (instances, so teardownEthernet() can unregister them) ----
    esp_err_t err;
    err = esp_event_handler_instance_register(ETH_EVENT, ESP_EVENT_ANY_ID, &EthWiFiManager::ethEventThunk,
                                              this, &m_ethEventInst);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "register ETH_EVENT failed: %s", esp_err_to_name(err));
        return fail();
    }

    err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &EthWiFiManager::ipEventThunk,
                                              this, &m_ipGotInst);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "register IP_EVENT_ETH_GOT_IP failed: %s", esp_err_to_name(err));
        return fail();
    }

    err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, &EthWiFiManager::ipEventThunk,
                                              this, &m_ipLostInst);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "register IP_EVENT_ETH_LOST_IP failed: %s", esp_err_to_name(err));
        return fail();
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    if (dhcpServerMode)
    {
        // Also posted for the soft-AP leases; onIpEvent() filters by netif.
        err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED,
                                                  &EthWiFiManager::ipEventThunk, this, &m_ipApAssignedInst);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "register IP_EVENT_AP_STAIPASSIGNED failed: %s", esp_err_to_name(err));
            return fail();
        }
    }
#endif

    esp_eth_mac_t *mac = nullptr;
    esp_eth_phy_t *phy = nullptr;

#if ETHWIFI_INTERNAL_EMAC
    if (m_config.ethernet.mode == EthernetMode::InternalEmac)
    {
        // ---- Internal RMII EMAC (ESP32 classic) ----
        eth_mac_config_t macCfg = ETH_MAC_DEFAULT_CONFIG();
        macCfg.rx_task_stack_size = m_config.ethernet.macRxTaskStackSize;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        // IDF 5.x: EMAC-specific config moved to eth_esp32_emac_config_t
        eth_esp32_emac_config_t emacCfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
        // IDF 5.4 added smi_gpio; IDF 6 removed smi_mdc/mdio_gpio_num.
        emacCfg.smi_gpio.mdc_num  = m_config.ethernet.emacMdcPin;
        emacCfg.smi_gpio.mdio_num = m_config.ethernet.emacMdioPin;
#else
        emacCfg.smi_mdc_gpio_num  = m_config.ethernet.emacMdcPin;
        emacCfg.smi_mdio_gpio_num = m_config.ethernet.emacMdioPin;
#endif
        emacCfg.clock_config.rmii.clock_mode =
            m_config.ethernet.emacRmiiClockExtInput ? EMAC_CLK_EXT_IN : EMAC_CLK_OUT;
        // emac_rmii_clock_gpio_t is an enum in IDF 5.x and a plain int in IDF 6
        emacCfg.clock_config.rmii.clock_gpio =
            (decltype(emacCfg.clock_config.rmii.clock_gpio))(int)m_config.ethernet.emacRmiiRefClkPin;
        mac = esp_eth_mac_new_esp32(&emacCfg, &macCfg);
#else
        // IDF 4.x: EMAC config is directly in eth_mac_config_t
        macCfg.smi_mdc_gpio_num   = m_config.ethernet.emacMdcPin;
        macCfg.smi_mdio_gpio_num  = m_config.ethernet.emacMdioPin;
        macCfg.clock_config.rmii.clock_mode =
            m_config.ethernet.emacRmiiClockExtInput ? EMAC_CLK_EXT_IN : EMAC_CLK_OUT;
        macCfg.clock_config.rmii.clock_gpio =
            (emac_rmii_clock_gpio_t)(int)m_config.ethernet.emacRmiiRefClkPin;
        mac = esp_eth_mac_new_esp32(&macCfg);
#endif // ESP_IDF_VERSION

        eth_phy_config_t phyCfg = ETH_PHY_DEFAULT_CONFIG();
        phyCfg.phy_addr             = m_config.ethernet.emacPhyAddr;
        phyCfg.reset_gpio_num       = m_config.ethernet.emacPhyResetPin;
        phyCfg.autonego_timeout_ms  = m_config.ethernet.emacAutoNegoTimeoutMs;

        switch (m_config.ethernet.emacPhyChip)
        {
        case EmacPhyChip::IP101:   phy = esp_eth_phy_new_ip101(&phyCfg);   break;
        case EmacPhyChip::RTL8201: phy = esp_eth_phy_new_rtl8201(&phyCfg); break;
        case EmacPhyChip::DP83848: phy = esp_eth_phy_new_dp83848(&phyCfg); break;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        case EmacPhyChip::KSZ8041:
        case EmacPhyChip::KSZ8081: phy = esp_eth_phy_new_ksz80xx(&phyCfg); break;
#else
        case EmacPhyChip::KSZ8041: phy = esp_eth_phy_new_ksz8041(&phyCfg); break;
        case EmacPhyChip::KSZ8081: phy = esp_eth_phy_new_ksz8081(&phyCfg); break;
#endif
        case EmacPhyChip::LAN8720:
        default:                   phy = esp_eth_phy_new_lan87xx(&phyCfg); break;
        }

        m_ethMac = mac;
        m_ethPhy = phy;
        if (mac == nullptr || phy == nullptr)
        {
            ESP_LOGE(m_config.logTag, "EMAC MAC/PHY init failed");
            return fail();
        }
    }
    else
#endif // ETHWIFI_INTERNAL_EMAC
    {
        // ---- SPI Ethernet module ----
        spi_bus_config_t busCfg = {};
        busCfg.mosi_io_num = m_config.ethernet.mosiPin;
        busCfg.miso_io_num = m_config.ethernet.misoPin;
        busCfg.sclk_io_num = m_config.ethernet.sckPin;
        busCfg.quadwp_io_num = GPIO_NUM_NC;
        busCfg.quadhd_io_num = GPIO_NUM_NC;

        err = spi_bus_initialize(m_config.ethernet.spiHost, &busCfg, SPI_DMA_CH_AUTO);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        {
            ESP_LOGE(m_config.logTag, "spi_bus_initialize failed: %s", esp_err_to_name(err));
            return fail();
        }
        // ESP_ERR_INVALID_STATE: the bus belongs to somebody else, never free it.
        m_ethOwnsSpiBus = (err == ESP_OK);

        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        {
            ESP_LOGE(m_config.logTag, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
            return fail();
        }

        m_spiDevCfg = {};
        m_spiDevCfg.mode = 0;
        m_spiDevCfg.clock_speed_hz = m_config.ethernet.spiClockHz;
        m_spiDevCfg.spics_io_num   = m_config.ethernet.csPin;
        m_spiDevCfg.queue_size     = m_config.ethernet.spiQueueSize;

        // Each chip uses different SPI frame encoding (command/address phase layout)
        switch (m_config.ethernet.spiModule)
        {
#if ETHWIFI_DM9051
        case SpiModule::DM9051:
            m_spiDevCfg.command_bits = 1;
            m_spiDevCfg.address_bits = 7;
            break;
#endif
#if ETHWIFI_KSZ8851SNL
        case SpiModule::KSZ8851SNL:
            m_spiDevCfg.command_bits = 16;
            m_spiDevCfg.address_bits = 0;
            break;
#endif
#if ETHWIFI_W5500
        case SpiModule::W5500:
            m_spiDevCfg.command_bits = 16;
            m_spiDevCfg.address_bits = 8;
            break;
#endif
        default:
            ESP_LOGE(m_config.logTag, "Selected SPI module is not compiled in (check ETHWIFI_NO_* build flags)");
            return fail();
        }

        eth_mac_config_t macCfg = ETH_MAC_DEFAULT_CONFIG();
        macCfg.rx_task_stack_size = m_config.ethernet.macRxTaskStackSize;
        eth_phy_config_t phyCfg = ETH_PHY_DEFAULT_CONFIG();
        // GPIO_NUM_NC (default) keeps the driver from touching any reset line. When set,
        // the library has already reset the module before the probe; the driver resets
        // the PHY once more during esp_eth_driver_install(), which is harmless.
        phyCfg.reset_gpio_num = m_config.ethernet.resetPin;

        switch (m_config.ethernet.spiModule)
        {
#if ETHWIFI_DM9051
        case SpiModule::DM9051:
        {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
            eth_dm9051_config_t dm9051Cfg = ETH_DM9051_DEFAULT_CONFIG(m_config.ethernet.spiHost, &m_spiDevCfg);
#else
            err = spi_bus_add_device(m_config.ethernet.spiHost, &m_spiDevCfg, &m_ethSpiDev);
            if (err != ESP_OK)
            {
                m_ethSpiDev = nullptr;
                ESP_LOGE(m_config.logTag, "spi_bus_add_device failed: %s", esp_err_to_name(err));
                return fail();
            }
            eth_dm9051_config_t dm9051Cfg = ETH_DM9051_DEFAULT_CONFIG(m_ethSpiDev);
#endif // ESP_IDF_VERSION
            dm9051Cfg.int_gpio_num = m_config.ethernet.intPin;
            mac = esp_eth_mac_new_dm9051(&dm9051Cfg, &macCfg);
            phy = esp_eth_phy_new_dm9051(&phyCfg);
            if (mac == nullptr || phy == nullptr)
                ESP_LOGE(m_config.logTag, "DM9051 MAC/PHY init failed");
            break;
        }
#endif // ETHWIFI_DM9051
#if ETHWIFI_KSZ8851SNL
        case SpiModule::KSZ8851SNL:
        {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
            eth_ksz8851snl_config_t kszCfg = ETH_KSZ8851SNL_DEFAULT_CONFIG(m_config.ethernet.spiHost, &m_spiDevCfg);
#else
            err = spi_bus_add_device(m_config.ethernet.spiHost, &m_spiDevCfg, &m_ethSpiDev);
            if (err != ESP_OK)
            {
                m_ethSpiDev = nullptr;
                ESP_LOGE(m_config.logTag, "spi_bus_add_device failed: %s", esp_err_to_name(err));
                return fail();
            }
            eth_ksz8851snl_config_t kszCfg = ETH_KSZ8851SNL_DEFAULT_CONFIG(m_ethSpiDev);
#endif // ESP_IDF_VERSION
            kszCfg.int_gpio_num = m_config.ethernet.intPin;
            mac = esp_eth_mac_new_ksz8851snl(&kszCfg, &macCfg);
            phy = esp_eth_phy_new_ksz8851snl(&phyCfg);
            if (mac == nullptr || phy == nullptr)
                ESP_LOGE(m_config.logTag, "KSZ8851SNL MAC/PHY init failed");
            break;
        }
#endif // ETHWIFI_KSZ8851SNL
#if ETHWIFI_W5500
        case SpiModule::W5500:
        {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
            eth_w5500_config_t w5500Cfg = ETH_W5500_DEFAULT_CONFIG(m_config.ethernet.spiHost, &m_spiDevCfg);
#else
            err = spi_bus_add_device(m_config.ethernet.spiHost, &m_spiDevCfg, &m_ethSpiDev);
            if (err != ESP_OK)
            {
                m_ethSpiDev = nullptr;
                ESP_LOGE(m_config.logTag, "spi_bus_add_device failed: %s", esp_err_to_name(err));
                return fail();
            }
            eth_w5500_config_t w5500Cfg = ETH_W5500_DEFAULT_CONFIG(m_ethSpiDev);
#endif // ESP_IDF_VERSION
            w5500Cfg.int_gpio_num = m_config.ethernet.intPin;
            mac = esp_eth_mac_new_w5500(&w5500Cfg, &macCfg);
            phy = esp_eth_phy_new_w5500(&phyCfg);
            if (mac == nullptr || phy == nullptr)
                ESP_LOGE(m_config.logTag, "W5500 MAC/PHY init failed");
            break;
        }
#endif // ETHWIFI_W5500
        default:
            ESP_LOGE(m_config.logTag, "Selected SPI module is not compiled in (check ETHWIFI_NO_* build flags)");
            break;
        }

        m_ethMac = mac;
        m_ethPhy = phy;
        if (mac == nullptr || phy == nullptr)
        {
            return fail();
        }
    } // end SPI block

    esp_eth_config_t ethCfg = ETH_DEFAULT_CONFIG(mac, phy);
#if ETHWIFI_INTERNAL_EMAC
    if (m_config.ethernet.mode == EthernetMode::InternalEmac)
    {
        ethCfg.check_link_period_ms  = m_config.ethernet.emacLinkCheckPeriodMs;
    }
#endif
    esp_eth_handle_t ethHandle = nullptr;
    err = esp_eth_driver_install(&ethCfg, &ethHandle);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "esp_eth_driver_install failed: %s", esp_err_to_name(err));
        return fail();
    }
    m_ethHandle = ethHandle;

    uint8_t macAddr[6] = {};
    err = esp_read_mac(macAddr, ESP_MAC_ETH);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "esp_read_mac failed: %s", esp_err_to_name(err));
        return fail();
    }

    ESP_LOGD(m_config.logTag, "[ETH] MAC: %02x:%02x:%02x:%02x:%02x:%02x",
             macAddr[0], macAddr[1], macAddr[2], macAddr[3], macAddr[4], macAddr[5]);

    err = esp_eth_ioctl(m_ethHandle, ETH_CMD_S_MAC_ADDR, macAddr);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "esp_eth_ioctl ETH_CMD_S_MAC_ADDR failed: %s", esp_err_to_name(err));
        return fail();
    }

    m_ethGlue = esp_eth_new_netif_glue(m_ethHandle);
    if (m_ethGlue == nullptr)
    {
        ESP_LOGE(m_config.logTag, "esp_eth_new_netif_glue failed");
        return fail();
    }

    err = esp_netif_attach(m_ethNetif, m_ethGlue);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "esp_netif_attach failed: %s", esp_err_to_name(err));
        return fail();
    }

    // ---- Addressing, applied while the driver is still stopped ----
    if (staticIp)
    {
        // Stop the DHCP client first so no DISCOVER ever leaves the interface, then
        // store the static configuration. The netif is not up yet, so ESP-IDF posts no
        // IP event here; the library reports the address itself on link-up.
        err = esp_netif_dhcpc_stop(m_ethNetif);
        if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED)
        {
            ESP_LOGE(m_config.logTag, "[ETH] esp_netif_dhcpc_stop failed: %s", esp_err_to_name(err));
            return fail();
        }

        esp_netif_ip_info_t ipInfo = {};
        ipInfo.ip = toEspIp4(m_config.ethernet.localIP);
        ipInfo.gw = toEspIp4(m_config.ethernet.gateway);
        ipInfo.netmask = toEspIp4(m_config.ethernet.subnet);
        err = esp_netif_set_ip_info(m_ethNetif, &ipInfo);
        if (err != ESP_OK)
        {
            ESP_LOGE(m_config.logTag, "[ETH] Static IP set failed: %s", esp_err_to_name(err));
            return fail();
        }

        if (m_config.ethernet.dns1 != IPAddress((uint32_t)0))
        {
            esp_netif_dns_info_t dnsMain = {};
            dnsMain.ip.u_addr.ip4 = toEspIp4(m_config.ethernet.dns1);
            dnsMain.ip.type = ESP_IPADDR_TYPE_V4;
            esp_netif_set_dns_info(m_ethNetif, ESP_NETIF_DNS_MAIN, &dnsMain);
        }
        if (m_config.ethernet.dns2 != IPAddress((uint32_t)0))
        {
            esp_netif_dns_info_t dnsBackup = {};
            dnsBackup.ip.u_addr.ip4 = toEspIp4(m_config.ethernet.dns2);
            dnsBackup.ip.type = ESP_IPADDR_TYPE_V4;
            esp_netif_set_dns_info(m_ethNetif, ESP_NETIF_DNS_BACKUP, &dnsBackup);
        }
        ESP_LOGI(m_config.logTag, "[ETH] Static IP configured: " IPSTR, IP2STR(&ipInfo.ip));
    }
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    else if (dhcpServerMode)
    {
        if (!configureDhcpServer())
        {
            return fail();
        }
    }
#endif

    ESP_LOGD(m_config.logTag, "[ETH] Starting driver...");
    err = esp_eth_start(m_ethHandle);
    if (err != ESP_OK)
    {
        ESP_LOGE(m_config.logTag, "esp_eth_start failed: %s", esp_err_to_name(err));
        return fail();
    }

    return true;
}

esp_netif_t *EthWiFiManager::wifiNetif() const
{
    return esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
}

void EthWiFiManager::startWiFi()
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(m_config.wifi.autoReconnect);

    if (!m_config.wifi.useDhcp)
    {
        const bool ok = WiFi.config(
            m_config.wifi.localIP,
            m_config.wifi.gateway,
            m_config.wifi.subnet,
            m_config.wifi.dns1,
            m_config.wifi.dns2);

        if (!ok)
        {
            ESP_LOGE(m_config.logTag, "[WiFi] Static IP config failed");
        }
        else
        {
            ESP_LOGI(m_config.logTag, "[WiFi] Static IP configured");
        }
    }

    ESP_LOGD(m_config.logTag, "[WiFi] Connecting to '%s'...", m_config.wifi.ssid != nullptr ? m_config.wifi.ssid : "<null>");
    WiFi.begin(m_config.wifi.ssid, m_config.wifi.password);
}

void EthWiFiManager::stopWiFi()
{
    ESP_LOGD(m_config.logTag, "[WiFi] Disconnecting (Ethernet active)");
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(false, false);
}

void EthWiFiManager::onEthEvent(int32_t eventId)
{
    switch (eventId)
    {
    case ETHERNET_EVENT_CONNECTED:
        m_ethLinkUp = true;
        m_ethHasIp = false;
        fireEvent(Event::EthLinkUp);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
        if (m_config.ethernet.dhcpServerEnabled)
        {
            // Local-only link: serve the peer, but never touch the default route,
            // the DNS servers or the WiFi STA, and do not report InterfaceChanged.
            ESP_LOGI(m_config.logTag, "[ETH] Link UP (DHCP server, local link only)");
            if (m_ethNetif != nullptr)
            {
                // Safety net: ESP-IDF normally has the server running already (it starts
                // together with the netif). Returns ALREADY_STARTED in that case.
                const esp_err_t startErr = esp_netif_dhcps_start(m_ethNetif);
                if (startErr != ESP_OK && startErr != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED)
                {
                    ESP_LOGW(m_config.logTag, "[ETH] esp_netif_dhcps_start failed: %s", esp_err_to_name(startErr));
                }
            }
            m_ethHasIp = true;
            fireEvent(Event::EthGotIP, m_config.ethernet.localIP);
            break;
        }
#endif // ESP_IDF_VERSION >= 5.1

        if (m_config.ethernet.useDhcp)
        {
            ESP_LOGI(m_config.logTag, "[ETH] Link UP (DHCP)");
            ESP_LOGD(m_config.logTag, "[ETH] Starting DHCP...");
        }
        else
        {
            ESP_LOGI(m_config.logTag, "[ETH] Link UP (Static IP)");
        }

        if (m_ethNetif != nullptr)
        {
            if (m_config.ethernet.useDhcp)
            {
                esp_netif_dhcpc_stop(m_ethNetif);
                esp_netif_dhcpc_start(m_ethNetif);
                // IDF may promote the ETH netif to "default" as soon as its
                // link is up, routing all traffic (including DNS) via ETH even
                // though DHCP has not completed and ETH has no IP yet.
                // Reassert WiFi as the default route to keep outbound traffic
                // flowing while DHCP negotiates (LAN8720 boot jitter fix).
                if (m_wifiEnabled)
                {
                    esp_netif_t *wifiNif = wifiNetif();
                    if (wifiNif != nullptr && WiFi.status() == WL_CONNECTED)
                    {
                        setDefaultNetif(wifiNif);
                    }
                }
            }
            else
            {
                // The static IP and DNS were stored before esp_eth_start() (initEthernet()),
                // and the DHCP client is stopped. ESP-IDF may or may not post its own
                // IP_EVENT_ETH_GOT_IP for it (onIpEvent() ignores it in static mode), so the
                // library is the single emitter of EthGotIP / InterfaceChanged here.
                m_ethHasIp = true;
                m_wifiFallbackActive = false; // ETH is up and routable; reset for any future down-episode
                ESP_LOGI(m_config.logTag, "[ETH] Static IP applied");
                fireEvent(Event::EthGotIP, m_config.ethernet.localIP);
                fireEvent(Event::InterfaceChanged, m_config.ethernet.localIP);
                setDefaultNetif(m_ethNetif);
                applyDnsFromNetif(m_ethNetif);
#if defined(ETHWIFI_AP_ROUTER)
                if (m_apRouterMode)
                {
                    updateApDns();
                }
                else
#endif
                {
                    stopWiFi();
                }
            }
        }
        break;

    case ETHERNET_EVENT_DISCONNECTED:
        m_ethLinkUp = false;
        m_ethHasIp = false;
        ESP_LOGW(m_config.logTag, "[ETH] Link DOWN");
        fireEvent(Event::EthLinkDown);
        if (m_config.ethernet.dhcpServerEnabled)
        {
            // Local-only link: the active route did not change, WiFi is untouched.
            break;
        }
        fireEvent(Event::InterfaceChanged);
#if defined(ETHWIFI_AP_ROUTER)
        if (!m_apRouterMode)
#endif
        {
            if (m_wifiEnabled)
            {
                if (WiFi.status() == WL_CONNECTED)
                {
                    // WiFi already has an IP and is actively routing — nothing to do.
                    ESP_LOGD(m_config.logTag, "[WiFi] Already connected, keeping existing connection");
                    // Explicitly restore WiFi as the default route.  IDF may have
                    // silently promoted ETH to default when its link came up (even
                    // without an IP), blackholing DNS queries and all outbound pings.
                    esp_netif_t *wifiNif = wifiNetif();
                    if (wifiNif != nullptr)
                    {
                        setDefaultNetif(wifiNif);
                        applyDnsFromNetif(wifiNif);
                    }
                }
                else if (m_wifiFallbackActive)
                {
                    // startWiFi() was already called for this ETH down-episode.
                    // Don't call it again — the WiFi stack is already connecting.
                    // This prevents a reconnect storm during LAN8720 boot-time
                    // auto-negotiation jitter (rapid ETH link flaps every ~500 ms).
                    ESP_LOGD(m_config.logTag, "[WiFi] Fallback already in progress");
                }
                else
                {
                    m_wifiFallbackActive = true;
                    ESP_LOGI(m_config.logTag, "[WiFi] Fallback active");
                    startWiFi();
                }
            }
            else
            {
                ESP_LOGD(m_config.logTag, "[WiFi] Fallback suppressed (WiFi disabled by user)");
            }
        }
        break;

    case ETHERNET_EVENT_START:
        ESP_LOGD(m_config.logTag, "[ETH] Driver started");
        // WiFi is started by begin() as the single authoritative call;
        // m_wifiFallbackActive is set before initEthernet() so this handler
        // never races with begin().
        break;

    default:
        break;
    }
}

void EthWiFiManager::onIpEvent(int32_t eventId, void *eventData)
{
    if (eventId == IP_EVENT_AP_STAIPASSIGNED)
    {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
        // Posted by the DHCP server of any netif, including the soft-AP: keep only ours.
        auto *ev = static_cast<ip_event_ap_staipassigned_t *>(eventData);
        if (ev != nullptr && m_ethNetif != nullptr && ev->esp_netif == m_ethNetif)
        {
            m_ethPeerIp = ev->ip.addr;
            ESP_LOGI(m_config.logTag, "[ETH] DHCP lease assigned to peer " IPSTR, IP2STR(&ev->ip));
            fireEvent(Event::EthClientAssigned, IPAddress(ev->ip.addr));
        }
#endif
        return;
    }

    if (eventId == IP_EVENT_ETH_GOT_IP)
    {
        auto *ev = static_cast<ip_event_got_ip_t *>(eventData);
        if (!m_config.ethernet.useDhcp)
        {
            // Static IP / DHCP server mode: EthGotIP and InterfaceChanged are fired by
            // the link-up handler, exactly once per link-up.
            ESP_LOGD(m_config.logTag, "[ETH] Ignoring IDF got-IP event (static configuration)");
            return;
        }
        // Discard stale DHCP completions: the DHCP ACK can arrive after
        // ETHERNET_EVENT_DISCONNECTED has already fired (the offer/ACK was
        // in-flight when the link went down).  If we honour it we call
        // stopWiFi() and point DNS at an unreachable ETH gateway.
        if (!m_ethLinkUp)
        {
            ESP_LOGW(m_config.logTag, "[ETH] Ignoring late DHCP completion (link already down)");
            return;
        }
        ESP_LOGI(m_config.logTag, "[ETH] IP=" IPSTR " GW=" IPSTR " MASK=" IPSTR " route=Ethernet",
                 IP2STR(&ev->ip_info.ip), IP2STR(&ev->ip_info.gw), IP2STR(&ev->ip_info.netmask));
        m_ethHasIp = true;
        m_wifiFallbackActive = false; // ETH is now up and routable; reset for any future down-episode
        // Set ETH as the default route and push its DHCP-provided DNS to the
        // global slots so getaddrinfo() resolves through the Ethernet path.
        setDefaultNetif(m_ethNetif);
        applyDnsFromNetif(m_ethNetif);
        {
            const IPAddress ethIp(ev->ip_info.ip.addr);
            fireEvent(Event::EthGotIP, ethIp);
            fireEvent(Event::InterfaceChanged, ethIp);
        }
#if defined(ETHWIFI_AP_ROUTER)
        if (m_apRouterMode)
        {
            updateApDns();
        }
        else
#endif
        {
            stopWiFi();
        }
        return;
    }

    if (eventId == IP_EVENT_STA_GOT_IP)
    {
        auto *ev = static_cast<ip_event_got_ip_t *>(eventData);
        if (!ethIsRoute())
        {
            ESP_LOGI(m_config.logTag, "[WiFi] IP=" IPSTR " GW=" IPSTR " MASK=" IPSTR " route=WiFi",
                     IP2STR(&ev->ip_info.ip), IP2STR(&ev->ip_info.gw), IP2STR(&ev->ip_info.netmask));
            // Set WiFi as the explicit default route and push its DHCP DNS to
            // the global slots so getaddrinfo() resolves via WiFi.
            esp_netif_t *wifiNif = wifiNetif();
            setDefaultNetif(wifiNif);
            applyDnsFromNetif(wifiNif);
            const IPAddress wifiIp(ev->ip_info.ip.addr);
            fireEvent(Event::WiFiGotIP, wifiIp);
            fireEvent(Event::InterfaceChanged, wifiIp);
        }
        else
        {
            ESP_LOGD(m_config.logTag, "[WiFi] IP=" IPSTR " (Ethernet preferred)", IP2STR(&ev->ip_info.ip));
        }
        return;
    }

    if (eventId == IP_EVENT_STA_LOST_IP)
    {
        ESP_LOGW(m_config.logTag, "[WiFi] Lost IP");
        return;
    }

    if (eventId == IP_EVENT_ETH_LOST_IP)
    {
        if (m_config.ethernet.dhcpServerEnabled)
        {
            return; // local-only link: not part of the failover logic
        }
        // This fires when the ETH IP address is released (cable pulled, DHCP
        // lease expired, etc.).  It is a reliable safety net for the case where
        // ETHERNET_EVENT_DISCONNECTED was missed by the IDF EMAC driver.
        ESP_LOGW(m_config.logTag, "[ETH] Lost IP");
        m_ethHasIp  = false;
        m_ethLinkUp = false;  // treat link as gone — ETHERNET_EVENT_DISCONNECTED may never arrive
        fireEvent(Event::EthLinkDown);
        fireEvent(Event::InterfaceChanged);
#if defined(ETHWIFI_AP_ROUTER)
        if (!m_apRouterMode)
#endif
        {
            if (m_wifiEnabled)
            {
                if (WiFi.status() == WL_CONNECTED)
                {
                    ESP_LOGD(m_config.logTag, "[WiFi] Already connected, keeping existing connection");
                    esp_netif_t *wifiNif = wifiNetif();
                    if (wifiNif != nullptr)
                    {
                        setDefaultNetif(wifiNif);
                        applyDnsFromNetif(wifiNif);
                    }
                }
                else if (m_wifiFallbackActive)
                {
                    ESP_LOGD(m_config.logTag, "[WiFi] Fallback already in progress");
                }
                else
                {
                    m_wifiFallbackActive = true;
                    ESP_LOGI(m_config.logTag, "[WiFi] Fallback active (ETH Lost IP)");
                    startWiFi();
                }
            }
        }
        return;
    }
}

void EthWiFiManager::onWiFiEvent(int32_t eventId)
{
    if (eventId == WIFI_EVENT_STA_CONNECTED)
    {
        ESP_LOGD(m_config.logTag, "[WiFi] Associated");
        fireEvent(Event::WiFiConnected);
        return;
    }

    if (eventId != WIFI_EVENT_STA_DISCONNECTED)
    {
        return;
    }

    fireEvent(Event::WiFiDisconnected);

    if (!m_wifiEnabled)
    {
        ESP_LOGD(m_config.logTag, "[WiFi] Disconnected (WiFi disabled by user, no reconnect)");
        return;
    }

    if (!ethIsRoute())
    {
        if (m_ethLinkUp && !m_config.ethernet.dhcpServerEnabled)
        {
            // ETH link is currently up (boot-time autoneg jitter or re-establishing).
            // Don't hammer WiFi reconnects — the ETH driver is still settling.
            ESP_LOGD(m_config.logTag, "[WiFi] Disconnected (ETH link active, waiting for ETH to settle)");
        }
        else if (m_config.wifi.autoReconnect)
        {
            // autoReconnect is enabled: the Arduino WiFi library handles retries internally
            // via its own WIFI_EVENT_STA_DISCONNECTED handler.  Calling esp_wifi_connect()
            // here as well would race with that handler, producing ESP_ERR_WIFI_STATE /
            // ESP_ERR_WIFI_CONN errors and a STA_LEAVING (reason 36) storm.
            ESP_LOGD(m_config.logTag, "[WiFi] Disconnected, autoReconnect will retry");
        }
        else
        {
            ESP_LOGW(m_config.logTag, "[WiFi] Disconnected, reconnecting...");
            fireEvent(Event::InterfaceChanged);
            esp_wifi_connect();
        }
        return;
    }

    ESP_LOGD(m_config.logTag, "[WiFi] Disconnected (Ethernet active, no reconnect)");
}

void EthWiFiManager::ethEventThunk(void *arg, esp_event_base_t, int32_t eventId, void *)
{
    auto *self = static_cast<EthWiFiManager *>(arg);
    if (self != nullptr)
    {
        self->onEthEvent(eventId);
    }
}

void EthWiFiManager::ipEventThunk(void *arg, esp_event_base_t, int32_t eventId, void *eventData)
{
    auto *self = static_cast<EthWiFiManager *>(arg);
    if (self != nullptr)
    {
        self->onIpEvent(eventId, eventData);
    }
}

void EthWiFiManager::wifiEventThunk(void *arg, esp_event_base_t, int32_t eventId, void *)
{
    auto *self = static_cast<EthWiFiManager *>(arg);
    if (self != nullptr)
    {
        self->onWiFiEvent(eventId);
    }
}
