/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_at.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_eth.h"
#include "esp_eth_mac_spi.h"
#include "esp_eth_phy.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_ip_addr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

#include "at_spi_eth_cmd.h"

#if CONFIG_AT_SPI_ETHERNET_ENABLED

#define ETH_NETIF_KEY "ETH"
#define WIFI_STA_NETIF_KEY "WIFI_STA_DEF"

static const char *TAG = "at-spi-eth";
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_eth_handle_t s_eth_handle;
static esp_eth_mac_t *s_eth_mac;
static esp_eth_phy_t *s_eth_phy;
static esp_netif_t *s_eth_netif;
static esp_eth_netif_glue_handle_t s_eth_netif_glue;
static bool s_eth_started;
static bool s_eth_link_up;
static bool s_static_ip_configured;
static esp_netif_ip_info_t s_static_ip_info;
static bool s_eth_event_handler_registered;
static bool s_ip_event_handler_registered;

static void at_spi_eth_event_handler(void *arg, esp_event_base_t event_base,
                                    int32_t event_id, void *event_data);
static void at_spi_eth_ip_event_handler(void *arg, esp_event_base_t event_base,
                                        int32_t event_id, void *event_data);

static bool at_spi_eth_get_started(void)
{
    bool started;
    portENTER_CRITICAL(&s_state_lock);
    started = s_eth_started;
    portEXIT_CRITICAL(&s_state_lock);
    return started;
}

static void at_spi_eth_set_started(bool started)
{
    portENTER_CRITICAL(&s_state_lock);
    s_eth_started = started;
    portEXIT_CRITICAL(&s_state_lock);
}

static bool at_spi_eth_get_link_up(void)
{
    bool link_up;
    portENTER_CRITICAL(&s_state_lock);
    link_up = s_eth_link_up;
    portEXIT_CRITICAL(&s_state_lock);
    return link_up;
}

static void at_spi_eth_set_link_up(bool link_up)
{
    portENTER_CRITICAL(&s_state_lock);
    s_eth_link_up = link_up;
    portEXIT_CRITICAL(&s_state_lock);
}

static void at_spi_eth_log_cleanup_error(esp_err_t err, const char *operation)
{
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "initialization cleanup failed while %s: %s", operation, esp_err_to_name(err));
    }
}

static bool at_spi_eth_get_static_ip(esp_netif_ip_info_t *ip_info)
{
    bool configured;
    portENTER_CRITICAL(&s_state_lock);
    configured = s_static_ip_configured;
    if (configured) {
        *ip_info = s_static_ip_info;
    }
    portEXIT_CRITICAL(&s_state_lock);
    return configured;
}

static bool at_spi_eth_write(const char *data, size_t length)
{
    if (length > INT32_MAX || esp_at_port_write_data((uint8_t *)data, (int32_t)length) != (int32_t)length) {
        ESP_LOGE(TAG, "failed to write AT response");
        return false;
    }
    return true;
}

static esp_err_t at_spi_eth_configure_static_ip(const esp_netif_ip_info_t *ip_info)
{
    esp_netif_dhcp_status_t dhcp_status;
    esp_err_t err = esp_netif_dhcpc_get_status(s_eth_netif, &dhcp_status);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to get Ethernet DHCP status: %s", esp_err_to_name(err));
        return err;
    }

    if (dhcp_status != ESP_NETIF_DHCP_STOPPED) {
        err = esp_netif_dhcpc_stop(s_eth_netif);
        if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
            ESP_LOGE(TAG, "failed to stop Ethernet DHCP client: %s", esp_err_to_name(err));
            return err;
        }
    }

    err = esp_netif_set_ip_info(s_eth_netif, ip_info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to set Ethernet static IP: %s", esp_err_to_name(err));
        if (dhcp_status == ESP_NETIF_DHCP_STARTED) {
            esp_err_t restart_err = esp_netif_dhcpc_start(s_eth_netif);
            if (restart_err != ESP_OK) {
                ESP_LOGE(TAG, "failed to restart Ethernet DHCP client: %s", esp_err_to_name(restart_err));
            }
        }
        return err;
    }

    portENTER_CRITICAL(&s_state_lock);
    s_static_ip_configured = true;
    s_static_ip_info = *ip_info;
    portEXIT_CRITICAL(&s_state_lock);
    return ESP_OK;
}

static bool at_spi_eth_init(void)
{
    esp_err_t err;
    bool spi_bus_initialized = false;

    if (s_eth_handle) {
        return true;
    }

    /* 以太网中断引脚 */
#if CONFIG_AT_SPI_ETH_INT_GPIO >= 0
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "failed to install GPIO ISR service: %s", esp_err_to_name(err));
        return false;
    }
#endif

    /* SPI总线初始化 */
    spi_bus_config_t spi_bus_config = {
        .miso_io_num = CONFIG_AT_SPI_ETH_SPI_MISO_GPIO,
        .mosi_io_num = CONFIG_AT_SPI_ETH_SPI_MOSI_GPIO,
        .sclk_io_num = CONFIG_AT_SPI_ETH_SPI_SCLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    err = spi_bus_initialize((spi_host_device_t)CONFIG_AT_SPI_ETH_SPI_HOST, &spi_bus_config, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to initialize SPI host %d: %s",
                 CONFIG_AT_SPI_ETH_SPI_HOST, esp_err_to_name(err));
        return false;
    }
    spi_bus_initialized = true;

    /* SPI属性配置 */
    spi_device_interface_config_t spi_device_config = {
        .mode = 0,
        .clock_speed_hz = CONFIG_AT_SPI_ETH_SPI_CLOCK_MHZ * 1000 * 1000,
        .queue_size = 20,
        .spics_io_num = CONFIG_AT_SPI_ETH_CS_GPIO,
    };

    /* w5500相关设置 */
    eth_w5500_config_t w5500_config =
        ETH_W5500_DEFAULT_CONFIG((spi_host_device_t)CONFIG_AT_SPI_ETH_SPI_HOST, &spi_device_config);
    w5500_config.int_gpio_num = CONFIG_AT_SPI_ETH_INT_GPIO;
#if CONFIG_AT_SPI_ETH_INT_GPIO < 0
    w5500_config.poll_period_ms = CONFIG_AT_SPI_ETH_POLLING_MS;
#endif

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num = CONFIG_AT_SPI_ETH_PHY_RESET_GPIO;
    s_eth_mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    if (!s_eth_mac) {
        ESP_LOGE(TAG, "failed to create W5500 MAC");
        goto fail;
    }

    s_eth_phy = esp_eth_phy_new_w5500(&phy_config);
    if (!s_eth_phy) {
        ESP_LOGE(TAG, "failed to create W5500 PHY");
        goto fail;
    }

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(s_eth_mac, s_eth_phy);
    err = esp_eth_driver_install(&eth_config, &s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to install W5500 driver: %s", esp_err_to_name(err));
        goto fail;
    }

    esp_netif_inherent_config_t netif_inherent_config = ESP_NETIF_INHERENT_DEFAULT_ETH();
    netif_inherent_config.if_key = ETH_NETIF_KEY;
    netif_inherent_config.if_desc = "eth";
    netif_inherent_config.route_prio = 110;
    esp_netif_config_t netif_config = {
        .base = &netif_inherent_config,
        .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH,
    };
    s_eth_netif = esp_netif_new(&netif_config);
    if (!s_eth_netif) {
        ESP_LOGE(TAG, "failed to create Ethernet network interface");
        goto fail;
    }

    s_eth_netif_glue = esp_eth_new_netif_glue(s_eth_handle);
    if (!s_eth_netif_glue) {
        ESP_LOGE(TAG, "failed to create Ethernet netif glue");
        goto fail;
    }
    err = esp_netif_attach(s_eth_netif, s_eth_netif_glue);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to attach Ethernet driver: %s", esp_err_to_name(err));
        goto fail;
    }

    err = esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, at_spi_eth_event_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to register Ethernet event handler: %s", esp_err_to_name(err));
        goto fail;
    }
    s_eth_event_handler_registered = true;

    err = esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, at_spi_eth_ip_event_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to register IP event handler: %s", esp_err_to_name(err));
        goto fail;
    }
    s_ip_event_handler_registered = true;

    err = esp_eth_start(s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to start W5500: %s", esp_err_to_name(err));
        goto fail;
    }
    at_spi_eth_set_started(true);
    ESP_LOGI(TAG, "W5500 initialized; SPI host=%d SCLK=%d MOSI=%d MISO=%d CS=%d INT=%d RESET=%d",
             CONFIG_AT_SPI_ETH_SPI_HOST, CONFIG_AT_SPI_ETH_SPI_SCLK_GPIO,
             CONFIG_AT_SPI_ETH_SPI_MOSI_GPIO, CONFIG_AT_SPI_ETH_SPI_MISO_GPIO,
             CONFIG_AT_SPI_ETH_CS_GPIO, CONFIG_AT_SPI_ETH_INT_GPIO,
             CONFIG_AT_SPI_ETH_PHY_RESET_GPIO);
    return true;

fail:
    if (s_ip_event_handler_registered) {
        at_spi_eth_log_cleanup_error(
            esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, at_spi_eth_ip_event_handler),
            "unregistering IP events");
        s_ip_event_handler_registered = false;
    }
    if (s_eth_event_handler_registered) {
        at_spi_eth_log_cleanup_error(
            esp_event_handler_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, at_spi_eth_event_handler),
            "unregistering Ethernet events");
        s_eth_event_handler_registered = false;
    }
    if (s_eth_netif_glue) {
        at_spi_eth_log_cleanup_error(esp_eth_del_netif_glue(s_eth_netif_glue), "deleting Ethernet netif glue");
        s_eth_netif_glue = NULL;
    }
    if (s_eth_netif) {
        esp_netif_destroy(s_eth_netif);
        s_eth_netif = NULL;
    }
    if (s_eth_handle) {
        at_spi_eth_log_cleanup_error(esp_eth_driver_uninstall(s_eth_handle), "uninstalling Ethernet driver");
        s_eth_handle = NULL;
    }
    if (s_eth_mac) {
        at_spi_eth_log_cleanup_error(s_eth_mac->del(s_eth_mac), "deleting W5500 MAC");
        s_eth_mac = NULL;
    }
    if (s_eth_phy) {
        at_spi_eth_log_cleanup_error(s_eth_phy->del(s_eth_phy), "deleting W5500 PHY");
        s_eth_phy = NULL;
    }
    if (spi_bus_initialized) {
        esp_err_t free_err = spi_bus_free((spi_host_device_t)CONFIG_AT_SPI_ETH_SPI_HOST);
        if (free_err != ESP_OK) {
            ESP_LOGE(TAG, "failed to free SPI bus after initialization error: %s", esp_err_to_name(free_err));
        }
    }
    return false;
}

static uint8_t at_test_cmd_eth(uint8_t *cmd_name)
{
    (void)cmd_name;
    return at_spi_eth_write("+ETH:(0,1)\r\n", sizeof("+ETH:(0,1)\r\n") - 1) ?
           ESP_AT_RESULT_CODE_OK : ESP_AT_RESULT_CODE_ERROR;
}

static uint8_t at_query_cmd_eth(uint8_t *cmd_name)
{
    (void)cmd_name;
    char response[48];
    int len = snprintf(response, sizeof(response), "+ETH:%d,%d\r\n",
                       at_spi_eth_get_started() ? 1 : 0, at_spi_eth_get_link_up() ? 1 : 0);
    if (len < 0 || len >= (int)sizeof(response) || !at_spi_eth_write(response, (size_t)len)) {
        ESP_LOGE(TAG, "failed to format Ethernet status");
        return ESP_AT_RESULT_CODE_ERROR;
    }
    return ESP_AT_RESULT_CODE_OK;
}

static uint8_t at_setup_cmd_eth(uint8_t para_num)
{
    int32_t enable;
    if (para_num != 1 || esp_at_get_para_as_digit(0, &enable) != ESP_AT_PARA_PARSE_RESULT_OK ||
        (enable != 0 && enable != 1)) {
        return ESP_AT_RESULT_CODE_ERROR;
    }

    if ((enable != 0) == at_spi_eth_get_started()) {
        return ESP_AT_RESULT_CODE_OK;
    }

    esp_err_t err = enable ? esp_eth_start(s_eth_handle) : esp_eth_stop(s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to %s Ethernet: %s", enable ? "start" : "stop", esp_err_to_name(err));
        return ESP_AT_RESULT_CODE_ERROR;
    }
    at_spi_eth_set_started(enable != 0);
    if (!enable) {
        at_spi_eth_set_link_up(false);
    }
    return ESP_AT_RESULT_CODE_OK;
}

static uint8_t at_test_cmd_cipeth(uint8_t *cmd_name)
{
    (void)cmd_name;
    static const char response[] = "+CIPETH:<\"ip\">[,<\"gateway\">,<\"netmask\">]\r\n";
    return at_spi_eth_write(response, sizeof(response) - 1) ?
           ESP_AT_RESULT_CODE_OK : ESP_AT_RESULT_CODE_ERROR;
}

static uint8_t at_query_cmd_cipeth(uint8_t *cmd_name)
{
    (void)cmd_name;
    esp_netif_ip_info_t ip_info = {0};
    esp_err_t err = esp_netif_get_ip_info(s_eth_netif, &ip_info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to read Ethernet IP information: %s", esp_err_to_name(err));
        return ESP_AT_RESULT_CODE_ERROR;
    }

    char response[160];
    int len = snprintf(response, sizeof(response),
                       "+CIPETH:ip:\"" IPSTR "\"\r\n"
                       "+CIPETH:gateway:\"" IPSTR "\"\r\n"
                       "+CIPETH:netmask:\"" IPSTR "\"\r\n",
                       IP2STR(&ip_info.ip), IP2STR(&ip_info.gw), IP2STR(&ip_info.netmask));
    if (len < 0 || len >= (int)sizeof(response) || !at_spi_eth_write(response, (size_t)len)) {
        ESP_LOGE(TAG, "failed to format Ethernet IP response");
        return ESP_AT_RESULT_CODE_ERROR;
    }
    return ESP_AT_RESULT_CODE_OK;
}

static esp_err_t at_spi_eth_parse_ip_parameter(int32_t index, esp_ip4_addr_t *ip)
{
    uint8_t *ip_string = NULL;
    if (esp_at_get_para_as_str(index, &ip_string) != ESP_AT_PARA_PARSE_RESULT_OK || !ip_string) {
        ESP_LOGE(TAG, "failed to parse CIPETH IPv4 parameter %ld", (long)index);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = esp_netif_str_to_ip4((char *)ip_string, ip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "invalid CIPETH IPv4 address: %s", (char *)ip_string);
    }
    return err;
}

static uint8_t at_setup_cmd_cipeth(uint8_t para_num)
{
    if (para_num != 1 && para_num != 3) {
        return ESP_AT_RESULT_CODE_ERROR;
    }

    esp_netif_ip_info_t ip_info = {0};
    esp_err_t err = esp_netif_get_ip_info(s_eth_netif, &ip_info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to read current Ethernet IP configuration: %s", esp_err_to_name(err));
        return ESP_AT_RESULT_CODE_ERROR;
    }

    if (at_spi_eth_parse_ip_parameter(0, &ip_info.ip) != ESP_OK) {
        return ESP_AT_RESULT_CODE_ERROR;
    }
    if (para_num == 3 &&
        (at_spi_eth_parse_ip_parameter(1, &ip_info.gw) != ESP_OK ||
         at_spi_eth_parse_ip_parameter(2, &ip_info.netmask) != ESP_OK)) {
        return ESP_AT_RESULT_CODE_ERROR;
    }

    return at_spi_eth_configure_static_ip(&ip_info) == ESP_OK ?
           ESP_AT_RESULT_CODE_OK : ESP_AT_RESULT_CODE_ERROR;
}

static uint8_t at_query_cmd_eth_mac(uint8_t *cmd_name)
{
    (void)cmd_name;
    uint8_t mac[6];
    esp_err_t err = esp_eth_ioctl(s_eth_handle, ETH_CMD_G_MAC_ADDR, mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to read Ethernet MAC address: %s", esp_err_to_name(err));
        return ESP_AT_RESULT_CODE_ERROR;
    }

    char response[32];
    int len = snprintf(response, sizeof(response), "+CIPETHMAC:\"%02x:%02x:%02x:%02x:%02x:%02x\"\r\n",
                       mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (len < 0 || len >= (int)sizeof(response) || !at_spi_eth_write(response, (size_t)len)) {
        ESP_LOGE(TAG, "failed to format Ethernet MAC response");
        return ESP_AT_RESULT_CODE_ERROR;
    }
    return ESP_AT_RESULT_CODE_OK;
}

static uint8_t at_test_cmd_netif(uint8_t *cmd_name)
{
    (void)cmd_name;
    return at_spi_eth_write("+NETIF:(\"WIFI\",\"ETH\")\r\n", sizeof("+NETIF:(\"WIFI\",\"ETH\")\r\n") - 1) ?
           ESP_AT_RESULT_CODE_OK : ESP_AT_RESULT_CODE_ERROR;
}

static uint8_t at_query_cmd_netif(uint8_t *cmd_name)
{
    (void)cmd_name;
    esp_netif_t *default_netif = esp_netif_get_default_netif();
    const char *selected_netif = "NONE";
    if (default_netif == s_eth_netif) {
        selected_netif = "ETH";
    } else if (default_netif == esp_netif_get_handle_from_ifkey(WIFI_STA_NETIF_KEY)) {
        selected_netif = "WIFI";
    }

    char response[32];
    int len = snprintf(response, sizeof(response), "+NETIF:%s\r\n", selected_netif);
    if (len < 0 || len >= (int)sizeof(response) || !at_spi_eth_write(response, (size_t)len)) {
        ESP_LOGE(TAG, "failed to format default network interface response");
        return ESP_AT_RESULT_CODE_ERROR;
    }
    return ESP_AT_RESULT_CODE_OK;
}

static uint8_t at_setup_cmd_netif(uint8_t para_num)
{
    uint8_t *requested_netif = NULL;
    if (para_num != 1 || esp_at_get_para_as_str(0, &requested_netif) != ESP_AT_PARA_PARSE_RESULT_OK ||
        !requested_netif) {
        return ESP_AT_RESULT_CODE_ERROR;
    }

    esp_netif_t *netif = NULL;
    if (strcmp((char *)requested_netif, "ETH") == 0) {
        netif = s_eth_netif;
    } else if (strcmp((char *)requested_netif, "WIFI") == 0) {
        netif = esp_netif_get_handle_from_ifkey(WIFI_STA_NETIF_KEY);
    } else {
        return ESP_AT_RESULT_CODE_ERROR;
    }
    if (!netif) {
        ESP_LOGE(TAG, "requested network interface is not initialized: %s", (char *)requested_netif);
        return ESP_AT_RESULT_CODE_ERROR;
    }

    esp_err_t err = esp_netif_set_default_netif(netif);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to select %s as the default interface: %s",
                 (char *)requested_netif, esp_err_to_name(err));
        return ESP_AT_RESULT_CODE_ERROR;
    }
    return ESP_AT_RESULT_CODE_OK;
}

static void at_spi_eth_event_handler(void *arg, esp_event_base_t event_base,
                                    int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    (void)event_data;

    const char *urc = NULL;
    if (event_id == ETHERNET_EVENT_CONNECTED) {
        at_spi_eth_set_link_up(true);
        esp_netif_ip_info_t ip_info;
        if (at_spi_eth_get_static_ip(&ip_info)) {
            esp_err_t err = at_spi_eth_configure_static_ip(&ip_info);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "failed to restore Ethernet static IP after link up: %s", esp_err_to_name(err));
            }
        }
        urc = "+ETH_CONNECTED\r\n";
    } else if (event_id == ETHERNET_EVENT_DISCONNECTED) {
        at_spi_eth_set_link_up(false);
        urc = "+ETH_DISCONNECTED\r\n";
    } else if (event_id == ETHERNET_EVENT_START) {
        at_spi_eth_set_started(true);
        at_spi_eth_set_link_up(false);
        // urc = "+ETH_STARTED\r\n";
    } else if (event_id == ETHERNET_EVENT_STOP) {
        at_spi_eth_set_started(false);
        at_spi_eth_set_link_up(false);
        // urc = "+ETH_STOPPED\r\n";
    } else {
        return ;
    }

    if (!at_spi_eth_write(urc, strlen(urc))) {
        ESP_LOGE(TAG, "failed to write Ethernet event URC");
    }
}

static void at_spi_eth_ip_event_handler(void *arg, esp_event_base_t event_base,
                                        int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    if (event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        if (!event) {
            ESP_LOGE(TAG, "Ethernet got-IP event has no event data");
            return;
        }

        esp_netif_ip_info_t static_ip_info;
        if (at_spi_eth_get_static_ip(&static_ip_info) &&
            (event->ip_info.ip.addr != static_ip_info.ip.addr ||
             event->ip_info.gw.addr != static_ip_info.gw.addr ||
             event->ip_info.netmask.addr != static_ip_info.netmask.addr)) {
            esp_err_t err = at_spi_eth_configure_static_ip(&static_ip_info);
            if (err == ESP_OK) {
                return;
            }
            ESP_LOGE(TAG, "failed to restore configured Ethernet static IP: %s", esp_err_to_name(err));
        }

        char urc[80];
        int len = snprintf(urc, sizeof(urc), "+ETH_GOT_IP:" IPSTR "\r\n",
                           IP2STR(&event->ip_info.ip));
        if (len < 0 || len >= (int)sizeof(urc) || !at_spi_eth_write(urc, (size_t)len)) {
            ESP_LOGE(TAG, "failed to format Ethernet got-IP URC");
        }
    } else if (event_id == IP_EVENT_ETH_LOST_IP) {
        if (!at_spi_eth_write("+ETH_LOST_IP\r\n", sizeof("+ETH_LOST_IP\r\n") - 1)) {
            ESP_LOGE(TAG, "failed to write Ethernet lost-IP URC");
        }
    }
}

static const esp_at_cmd_struct at_spi_eth_cmds[] = {
    {"+ETH", at_test_cmd_eth, at_query_cmd_eth, at_setup_cmd_eth, NULL},
    {"+CIPETH", at_test_cmd_cipeth, at_query_cmd_cipeth, at_setup_cmd_cipeth, NULL},
    {"+CIPETHMAC", NULL, at_query_cmd_eth_mac, NULL, NULL},
    {"+NETIF", at_test_cmd_netif, at_query_cmd_netif, at_setup_cmd_netif, NULL},
};

#endif // CONFIG_AT_SPI_ETHERNET_ENABLED

bool at_spi_eth_cmd_register(void)
{
#if CONFIG_AT_SPI_ETHERNET_ENABLED
    if (!at_spi_eth_init()) {
        return false;
    }
    if (!esp_at_custom_cmd_array_regist(at_spi_eth_cmds,
                                        sizeof(at_spi_eth_cmds) / sizeof(at_spi_eth_cmds[0]))) {
        ESP_LOGE(TAG, "failed to register SPI Ethernet AT commands");
        return false;
    }
#endif
    return true;
}
