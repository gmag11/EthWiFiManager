#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include <esp_eth.h>
#include <esp_eth_mac.h>
#include <esp_eth_phy.h>
#include <esp_event.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_wifi.h>
// ESP-IDF 6 dropped the HT20/HT40 names (IDF 5.x has both, IDF 4.4 only HT*).
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define EWM_WIFI_BW_20 WIFI_BW20
#define EWM_WIFI_BW_40 WIFI_BW40
#else
#define EWM_WIFI_BW_20 WIFI_BW_HT20
#define EWM_WIFI_BW_40 WIFI_BW_HT40
#endif

#include <driver/gpio.h>
#include <driver/spi_master.h>
#include <sdkconfig.h>
#include <functional>

// ── AP-Router feature flag ─────────────────────────────────────────────────────
// AP-Router mode (WiFi AP + Ethernet NAT + built-in DNS forwarder) is compiled
// out by default to keep the binary small for non-router builds.
// Enable by adding  -DETHWIFI_AP_ROUTER  to build_flags in platformio.ini.
// ─────────────────────────────────────────────────────────────────────────────
#if defined(ETHWIFI_AP_ROUTER)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/sockets.h>
#include <fcntl.h>
#if defined(CONFIG_LWIP_IPV4_NAPT) && CONFIG_LWIP_IPV4_NAPT
#include <lwip/lwip_napt.h>
#include <lwip/tcpip.h>

#endif
#endif // ETHWIFI_AP_ROUTER

// ── ESP-IDF 6 (Arduino 4) compatibility ──────────────────────────────────────
// IDF 6 moved the SPI Ethernet drivers out of esp_eth into managed components
// (espressif__w5500, __dm9051, __ksz8851snl), so their CONFIG_ETH_SPI_ETHERNET_*
// symbols are no longer set: detect them by header, as Arduino's ETH.h does.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
  #if defined __has_include && __has_include("esp_eth_phy_w5500.h")
    #define CONFIG_ETH_SPI_ETHERNET_W5500 1
    #include "esp_eth_mac_w5500.h"
    #include "esp_eth_phy_w5500.h"
  #endif
  #if defined __has_include && __has_include("esp_eth_phy_dm9051.h")
    #define CONFIG_ETH_SPI_ETHERNET_DM9051 1
    #include "esp_eth_mac_dm9051.h"
    #include "esp_eth_phy_dm9051.h"
  #endif
  #if defined __has_include && __has_include("esp_eth_phy_ksz8851snl.h")
    #define CONFIG_ETH_SPI_ETHERNET_KSZ8851SNL 1
    #include "esp_eth_mac_ksz8851snl.h"
    #include "esp_eth_phy_ksz8851snl.h"
  #endif
#endif

// ── EthWiFiManager per-module feature flags ───────────────────────────────────
// Each Ethernet backend is enabled by default when the underlying ESP-IDF
// Kconfig supports it. Opt out of individual backends to save flash by passing
// -DETHWIFI_NO_W5500, -DETHWIFI_NO_DM9051, -DETHWIFI_NO_KSZ8851SNL, or
// -DETHWIFI_NO_INTERNAL_EMAC via build_flags in platformio.ini.
//
// Example (save ~10 KB by disabling unused SPI modules):
//   build_flags = -DETHWIFI_NO_DM9051 -DETHWIFI_NO_KSZ8851SNL
// ─────────────────────────────────────────────────────────────────────────────
#if defined(CONFIG_ETH_SPI_ETHERNET_W5500) && !defined(ETHWIFI_NO_W5500)
  #define ETHWIFI_W5500 1
#endif
#if defined(CONFIG_ETH_SPI_ETHERNET_DM9051) && !defined(ETHWIFI_NO_DM9051)
  #define ETHWIFI_DM9051 1
#endif
#if defined(CONFIG_ETH_SPI_ETHERNET_KSZ8851SNL) && !defined(ETHWIFI_NO_KSZ8851SNL)
  #define ETHWIFI_KSZ8851SNL 1
#endif
#if defined(CONFIG_ETH_USE_ESP32_EMAC) && !defined(ETHWIFI_NO_INTERNAL_EMAC)
  #define ETHWIFI_INTERNAL_EMAC 1
#endif

#if !defined(ETHWIFI_W5500) && !defined(ETHWIFI_DM9051) && \
    !defined(ETHWIFI_KSZ8851SNL) && !defined(ETHWIFI_INTERNAL_EMAC)
  #pragma message("EthWiFiManager: no Ethernet backend is enabled — Ethernet "\
                  "will always be disabled. Enable at least one backend by "\
                  "removing the corresponding ETHWIFI_NO_* flag.")
#endif
// ─────────────────────────────────────────────────────────────────────────────

class EthWiFiManager
{
public:
    enum class ActiveInterface
    {
        None,
        WiFi,
        Ethernet,
    };

    /// Events reported to the user callback registered with onEvent().
    enum class Event
    {
        EthLinkUp,          ///< Ethernet cable connected / carrier detected
        EthLinkDown,        ///< Ethernet cable disconnected (IP is also lost)
        EthGotIP,           ///< Ethernet obtained an IP address
        WiFiConnected,      ///< WiFi STA associated with AP (layer 2 only)
        WiFiDisconnected,   ///< WiFi STA disconnected from AP (IP is also lost)
        WiFiGotIP,          ///< WiFi obtained an IP — only fired when Ethernet is not active
        InterfaceChanged,   ///< Active interface changed (Eth<->WiFi or ->None)
        EthernetDisabled,   ///< SPI module not detected at startup; Ethernet was disabled
        EthClientAssigned,  ///< Ethernet DHCP server leased an address to the peer (ip = peer address)
    };

    /// Callback invoked on network state changes.
    /// ip is the relevant address (0.0.0.0 if not applicable).
    /// Called from the ESP-IDF event loop task — keep handlers short or defer work.
    using EventCallback = std::function<void(Event event, IPAddress ip)>;

    enum class SpiModule
    {
        W5500,
        DM9051,
        KSZ8851SNL,
    };

    /// Selects between an SPI-attached module and the internal RMII EMAC (ESP32 classic only).
    enum class EthernetMode
    {
        Spi,         ///< External SPI module (W5500, DM9051, KSZ8851SNL)
#if ETHWIFI_INTERNAL_EMAC
        InternalEmac ///< Internal RMII EMAC with external PHY — ESP32 classic only
#endif
    };

#if ETHWIFI_INTERNAL_EMAC
    /// PHY chip wired to the internal EMAC via RMII.
    enum class EmacPhyChip
    {
        IP101,       ///< IC Plus IP101
        RTL8201,     ///< Realtek RTL8201
        LAN8720,     ///< Microchip LAN8720 / LAN87xx family
        DP83848,     ///< TI DP83848
        KSZ8041,     ///< Microchip KSZ8041
        KSZ8081,     ///< Microchip KSZ8081
    };
#endif

    struct WiFiConfig
    {
        bool enabled = true;          ///< false = WiFi disabled from boot (e.g. ETH_ONLY mode)
        const char *ssid = nullptr;
        const char *password = nullptr;
        bool autoReconnect = true;
        bool useDhcp = true;
        IPAddress localIP = IPAddress((uint32_t)0);
        IPAddress gateway = IPAddress((uint32_t)0);
        IPAddress subnet = IPAddress((uint32_t)0);
        IPAddress dns1 = IPAddress((uint32_t)0);
        IPAddress dns2 = IPAddress((uint32_t)0);

        bool config(IPAddress local_ip, IPAddress gateway_ip, IPAddress subnet_mask,
                    IPAddress dns1_ip = IPAddress((uint32_t)0),
                    IPAddress dns2_ip = IPAddress((uint32_t)0))
        {
            localIP = local_ip;
            gateway = gateway_ip;
            subnet = subnet_mask;
            dns1 = dns1_ip;
            dns2 = dns2_ip;
            useDhcp = false;
            return true;
        }

        void useDHCP()
        {
            useDhcp = true;
        }
    };

    /// Configuration for the soft-AP (independent of AP-Router mode).
    struct ApConfig
    {
        const char *ssid           = "ESP32-AP";   ///< AP network name
        const char *password       = nullptr;       ///< nullptr or <8 chars → open; ≥8 chars → WPA2-PSK
        uint8_t     channel        = 1;             ///< 802.11 channel (ignored when STA is connected; the STA channel is used instead)
        wifi_bandwidth_t bandwidth = EWM_WIFI_BW_20;  ///< Channel bandwidth: WIFI_BW_HT20 or WIFI_BW_HT40
        uint8_t     maxConnections = 4;             ///< Maximum simultaneous AP clients
        IPAddress   localIP        = IPAddress(192, 168, 4, 1);
        IPAddress   gateway        = IPAddress(192, 168, 4, 1);
        IPAddress   subnet         = IPAddress(255, 255, 255, 0);
    };

    struct EthernetConfig
    {
        bool enabled = true;

        // Select Ethernet backend
#if ETHWIFI_INTERNAL_EMAC
        EthernetMode mode = EthernetMode::InternalEmac; ///< Default: internal EMAC when available and not disabled
#else
        EthernetMode mode = EthernetMode::Spi;          ///< Default: SPI module
#endif

        // --- SPI module (used when mode == Spi) ---
        SpiModule spiModule = SpiModule::W5500;
        spi_host_device_t spiHost = SPI2_HOST;
        gpio_num_t sckPin = GPIO_NUM_13;
        gpio_num_t misoPin = GPIO_NUM_12;
        gpio_num_t mosiPin = GPIO_NUM_11;
        gpio_num_t csPin = GPIO_NUM_14;
        gpio_num_t intPin = GPIO_NUM_10;
        int spiClockHz = 20 * 1000 * 1000;
        int spiQueueSize = 20;
        int macRxTaskStackSize = 4096;
        /// Hardware reset pin of the SPI module (RST), or GPIO_NUM_NC when it is not wired.
        /// When set, the library resets the module before probing it (RST low for 1 ms,
        /// then 10 ms settle) and also passes the pin to the ESP-IDF PHY driver.
        /// This lets the module recover after a warm reboot (watchdog, ESP.restart())
        /// without a power cycle. Reference board (Waveshare ESP32-S3-ETH): GPIO_NUM_9.
        gpio_num_t resetPin = GPIO_NUM_NC;

#if ETHWIFI_INTERNAL_EMAC
        // --- Internal EMAC + external PHY via RMII (used when mode == InternalEmac; ESP32 only) ---
        EmacPhyChip emacPhyChip = EmacPhyChip::LAN8720; ///< PHY chip model
        int emacPhyAddr = 1;                             ///< SMI PHY address (1 = typical; -1 = auto-detect)
        gpio_num_t emacMdcPin = GPIO_NUM_23;             ///< RMII MDC clock pin
        gpio_num_t emacMdioPin = GPIO_NUM_18;            ///< RMII MDIO data pin
        gpio_num_t emacPhyResetPin = GPIO_NUM_NC;        ///< Active-low PHY reset, or GPIO_NUM_NC
        gpio_num_t emacRmiiRefClkPin = GPIO_NUM_0;       ///< REF_CLK pin — GPIO0 typical for external input
        bool emacRmiiClockExtInput = true;               ///< true = PHY drives REF_CLK (most boards)
        /// Auto-negotiation timeout in ms (eth_phy_config_t::autonego_timeout_ms).
        /// IDF default: 4000. Reduce to 1000–2000 to speed up link recovery after a link flap.
        uint32_t emacAutoNegoTimeoutMs = 4000;
        /// How often the driver polls the PHY for link state changes, in ms
        /// (esp_eth_config_t::check_link_period_ms). IDF default: 2000.
        /// Reduce to 500–1000 to detect cable plug/unplug events faster.
        uint32_t emacLinkCheckPeriodMs = 2000;
#endif

        bool useDhcp = true;
        IPAddress localIP = IPAddress((uint32_t)0);
        IPAddress gateway = IPAddress((uint32_t)0);
        IPAddress subnet = IPAddress((uint32_t)0);
        IPAddress dns1 = IPAddress((uint32_t)0);
        IPAddress dns2 = IPAddress((uint32_t)0);

        // --- DHCP server mode (point-to-point link, opt-in; requires ESP-IDF >= 5.1) ---
        /// true = the ESP32 serves DHCP leases on the Ethernet link. Set it with dhcpServer().
        /// Ethernet then becomes a local-only interface: it is never the default route,
        /// never stops the WiFi STA and does not take part in Ethernet/WiFi failover.
        bool dhcpServerEnabled = false;
        /// First address of the lease pool. 0.0.0.0 (default) = server address + 1.
        IPAddress dhcpPoolStart = IPAddress((uint32_t)0);
        /// Number of addresses in the lease pool. Default 1: the peer always gets the same IP.
        /// (ESP-IDF rejects a pool whose start equals its end, so with a size of 1 the
        /// pool handed to the DHCP server is {start, start+1}. With a single peer it
        /// always receives the first address.)
        uint8_t dhcpPoolSize = 1;

        bool config(IPAddress local_ip, IPAddress gateway_ip, IPAddress subnet_mask,
                    IPAddress dns1_ip = IPAddress((uint32_t)0),
                    IPAddress dns2_ip = IPAddress((uint32_t)0))
        {
            localIP = local_ip;
            gateway = gateway_ip;
            subnet = subnet_mask;
            dns1 = dns1_ip;
            dns2 = dns2_ip;
            useDhcp = false;
            dhcpServerEnabled = false;
            return true;
        }

        void useDHCP()
        {
            useDhcp = true;
            dhcpServerEnabled = false;
        }

        /// Serve DHCP leases on the Ethernet link with the given server address and netmask.
        /// Use dhcpPoolStart / dhcpPoolSize to override the default pool (a single address,
        /// server + 1). No router and no DNS server are offered to the peer.
        /// Requires ESP-IDF >= 5.1: begin() fails on older versions.
        void dhcpServer(IPAddress server_ip, IPAddress subnet_mask)
        {
            localIP = server_ip;
            gateway = IPAddress((uint32_t)0);
            subnet = subnet_mask;
            dns1 = IPAddress((uint32_t)0);
            dns2 = IPAddress((uint32_t)0);
            useDhcp = false;
            dhcpServerEnabled = true;
        }
    };

    struct Config
    {
        const char *logTag = "EthWiFiManager";
        WiFiConfig wifi = {};
        EthernetConfig ethernet = {};
    };

#if defined(ETHWIFI_AP_ROUTER)
    /// Configuration for AP-Router mode: Ethernet upstream + WiFi AP with NAT.
    /// Requires CONFIG_LWIP_IP_FORWARD=y and CONFIG_LWIP_IPV4_NAPT=y in sdkconfig.
    /// Also requires -DETHWIFI_AP_ROUTER in build_flags.
    struct ApRouterConfig
    {
        const char *logTag = "EthWiFiManager";
        EthernetConfig ethernet = {};

        // WiFi AP settings
        const char *apSsid = "ESP32-Router";
        const char *apPassword = nullptr; ///< nullptr or <8 chars = open; >=8 chars = WPA2-PSK
        uint8_t apChannel = 1;
        uint8_t apMaxConnections = 4;

        // AP subnet — must differ from the Ethernet subnet
        IPAddress apLocalIP = IPAddress(192, 168, 4, 1);
        IPAddress apGateway = IPAddress(192, 168, 4, 1);
        IPAddress apSubnet  = IPAddress(255, 255, 255, 0);

        /// Initial upstream DNS used by the built-in DNS forwarder before Ethernet
        /// obtains its own DNS from DHCP. Overridden automatically once Ethernet
        /// has an IP. Set to IPAddress(0,0,0,0) to leave unset until Ethernet is up.
        IPAddress apFallbackDns = IPAddress(8, 8, 8, 8);
    };
#endif // ETHWIFI_AP_ROUTER

    bool begin(const Config &config);

#if defined(ETHWIFI_AP_ROUTER)
    /// Start in AP-Router mode: WiFi AP shares the Ethernet connection via NAT.
    /// Compile with -DETHWIFI_AP_ROUTER to enable this mode.
    bool beginApRouter(const ApRouterConfig &config);
#endif // ETHWIFI_AP_ROUTER

    wl_status_t status() const;
    IPAddress localIP() const;
    IPAddress gatewayIP() const;
    IPAddress subnetMask() const;
    int32_t RSSI() const;

    bool ethernetLinkUp() const;
    bool ethernetHasIP() const;

    /// Address of the peer connected to the Ethernet port in DHCP server mode.
    /// Returns the most recently leased address, or, before any lease, the first pool
    /// address when the pool has a single address. Returns 0.0.0.0 otherwise
    /// (not in DHCP server mode, or a larger pool with no lease yet).
    IPAddress ethernetPeerIP() const;
    bool isEthernetEnabled() const; ///< true when the Ethernet driver is installed and running
    bool isWiFiEnabled() const;     ///< true unless disableWiFi() has been called
    ActiveInterface activeInterface() const;
    const char *activeInterfaceName() const;

    /// Register a callback invoked on network state changes.
    /// May be called before or after begin(). Replaces any previously registered callback.
    void onEvent(EventCallback cb);

    // ── Dynamic control ───────────────────────────────────────────────────────
    /// Enable Ethernet. If the driver is already installed (begin() was called with
    /// ethernet.enabled=true) it is simply (re)started. If not, the SPI module is
    /// probed and the driver is installed from scratch.
    bool enableEthernet();

    /// Stop the Ethernet driver. Triggers EthLinkDown + InterfaceChanged events
    /// and activates the WiFi fallback if WiFi is enabled.
    bool disableEthernet();

    /// Reconfigure and (re)connect the WiFi STA interface.
    /// Replaces the WiFi credentials / IP config and starts the connection.
    bool enableWiFi(const WiFiConfig &cfg);

    /// Disconnect and disable the WiFi STA interface.
    /// Auto-reconnect is suppressed until enableWiFi() is called again.
    bool disableWiFi();

    /// Start (or reconfigure) the soft-AP.
    /// If the STA is already connected the AP channel is forced to match the STA channel.
    bool enableAP(const ApConfig &cfg);

    /// Stop the soft-AP and disconnect all associated clients.
    bool disableAP();

    /// Returns true when the soft-AP is currently active.
    bool isAPActive() const;

    // ── Unified status ────────────────────────────────────────────────────────

    /// Returns true when any interface (Ethernet or WiFi STA) has a valid IP.
    /// Equivalent to ethernetHasIP() || (status() == WL_CONNECTED).
    bool isConnected() const;

    /// Returns the IP address of the soft-AP interface.
    /// Returns 0.0.0.0 when the AP is not active.
    IPAddress apLocalIP() const;

    /// Returns the current IP of the Ethernet interface only.
    /// Returns 0.0.0.0 when Ethernet has no IP (useful in BOTH mode).
    IPAddress getEthernetIP() const;

    /// Returns the current IP of the WiFi STA interface only.
    /// Returns 0.0.0.0 when WiFi STA has no IP (useful in BOTH mode).
    IPAddress getWiFiIP() const;

    // ── WiFi scan API (thin wrappers) ─────────────────────────────────────────

    /// Start a WiFi network scan.
    /// Pass async=true to return immediately (WIFI_SCAN_RUNNING = -1) and poll
    /// scanComplete() for the result. Returns the number of found networks on
    /// completion, or WIFI_SCAN_RUNNING / WIFI_SCAN_FAILED.
    int16_t scanNetworks(bool async = false, bool show_hidden = false,
                         bool passive = false, uint32_t max_ms_per_chan = 300,
                         uint8_t channel = 0);

    /// Poll a running async scan.
    /// Returns the number of found networks, WIFI_SCAN_RUNNING, or WIFI_SCAN_FAILED.
    int16_t scanComplete() const;

    /// Free the memory allocated for the last scan results.
    void scanDelete();

    /// SSID of the i-th network returned by the last scanNetworks() call.
    String scannedSSID(uint8_t i) const;

    /// RSSI (signal strength) of the i-th scanned network (dBm).
    int32_t scannedRSSI(uint8_t i) const;

    /// Authentication mode of the i-th scanned network.
    wifi_auth_mode_t scannedEncryptionType(uint8_t i) const;

    /// Channel of the i-th scanned network.
    int32_t scannedChannel(uint8_t i) const;

    // ── Credential management ─────────────────────────────────────────────────

    /// Update WiFi SSID and password without triggering a reconnection.
    /// Call reconnect() afterwards to apply the new credentials.
    /// The caller is responsible for keeping the pointed-to strings alive.
    void setWiFiCredentials(const char *ssid, const char *password);

    /// Force a clean WiFi reconnection using the current credentials.
    /// Unlike disableWiFi() + enableWiFi(), this does NOT emit a WiFiDisconnected
    /// event caused by an explicit disable, so observers see a natural reconnect.
    /// No-op when WiFi is disabled via disableWiFi().
    bool reconnect();

private:
    static EthWiFiManager *s_instance;

    Config m_config = {};
    bool m_started = false;
    bool m_eventsRegistered = false;

    esp_netif_t *m_ethNetif = nullptr;
    esp_eth_handle_t m_ethHandle = nullptr;
    esp_eth_netif_glue_handle_t m_ethGlue = nullptr;
    esp_eth_mac_t *m_ethMac = nullptr;   ///< owned by us until released in teardownEthernet()
    esp_eth_phy_t *m_ethPhy = nullptr;   ///< owned by us until released in teardownEthernet()
    bool m_ethOwnsSpiBus = false;        ///< true when initEthernet() initialised the SPI bus
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
    /// IDF 4.x only: SPI device attached by initEthernet(). The W5500 and DM9051 MAC drivers
    /// of IDF 4.4 do not remove it in del(), so teardownEthernet() must.
    spi_device_handle_t m_ethSpiDev = nullptr;
#endif

    // Handler instances, kept so teardownEthernet() can unregister them precisely.
    esp_event_handler_instance_t m_ethEventInst = nullptr;
    esp_event_handler_instance_t m_ipGotInst = nullptr;
    esp_event_handler_instance_t m_ipLostInst = nullptr;
    esp_event_handler_instance_t m_ipApAssignedInst = nullptr;

    esp_netif_ip_info_t m_ethServerIpInfo = {};  ///< address of the DHCP-server netif
    volatile uint32_t m_ethPeerIp = 0;           ///< last leased peer address (network byte order)

#if defined(ETHWIFI_AP_ROUTER)
    bool m_apRouterMode = false;
    ApRouterConfig m_apRouterConfig = {};
    esp_netif_t *m_apNetif = nullptr;

    // DNS proxy
    static constexpr uint16_t DNS_PROXY_PORT    = 53;
    static constexpr int      DNS_PROXY_PENDING = 8;    ///< max concurrent queries
    static constexpr uint32_t DNS_PROXY_TIMEOUT = 3000; ///< ms per upstream query
    TaskHandle_t              m_dnsProxyTask    = nullptr;
    volatile uint32_t         m_upstreamDns     = 0;   ///< upstream DNS in network byte order
#endif // ETHWIFI_AP_ROUTER

    spi_device_interface_config_t m_spiDevCfg = {};

    volatile bool m_ethHasIp = false;
    volatile bool m_ethLinkUp = false;
    /// True once WiFi fallback has been triggered (startWiFi called) for the
    /// current Ethernet down-episode.  Prevents repeated startWiFi() calls
    /// during LAN8720 boot-time auto-negotation jitter (rapid ETH link flaps).
    /// Cleared when ETH successfully obtains an IP address.
    bool m_wifiFallbackActive = false;

    bool m_wifiEnabled = true;   ///< false after disableWiFi(); suppresses auto-reconnect
    bool m_apActive    = false;  ///< true when soft-AP is running
    ApConfig m_apConfig = {};

    EventCallback m_eventCallback;
    void fireEvent(Event event, IPAddress ip = IPAddress((uint32_t)0));

    bool initCore();
    bool initWiFi();
    bool initEthernet();
    void teardownEthernet();
    void resetSpiModule();
    bool probeSpiModule();
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
    bool configureDhcpServer();
#endif

    /// true when Ethernet carries the default route (it has an IP and is not a
    /// local-only DHCP-server link).
    bool ethIsRoute() const { return m_ethHasIp && !m_config.ethernet.dhcpServerEnabled; }

    esp_netif_t *wifiNetif() const;
    void startWiFi();
    void stopWiFi();

#if defined(ETHWIFI_AP_ROUTER)
    bool initApRouter();
    void updateApDns();
    void startDnsProxy();
    void stopDnsProxy();
    void dnsProxyLoop();
    static void dnsProxyTaskThunk(void *arg);
#endif // ETHWIFI_AP_ROUTER

    void onEthEvent(int32_t eventId);
    void onIpEvent(int32_t eventId, void *eventData);
    void onWiFiEvent(int32_t eventId);

    static void ethEventThunk(void *arg, esp_event_base_t base, int32_t eventId, void *eventData);
    static void ipEventThunk(void *arg, esp_event_base_t base, int32_t eventId, void *eventData);
    static void wifiEventThunk(void *arg, esp_event_base_t base, int32_t eventId, void *eventData);
};
