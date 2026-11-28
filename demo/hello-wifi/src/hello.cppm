module;

#include <cerrno>
#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

export module hello;

namespace {
constexpr auto tag = "hello-wifi";
constexpr auto ssid = "gbus-hello-wifi";
constexpr auto password = "gbus-demo-123";
constexpr int port = 3333;

void serve_client(int client)
{
    timeval timeout{30, 0};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    char buffer[512];
    for (;;) {
        const int received = recv(client, buffer, sizeof(buffer), 0);
        if (received <= 0) {
            return;
        }
        ESP_LOGI(tag, "Received %d bytes", received);
        int sent = 0;
        while (sent < received) {
            const int count = send(client, buffer + sent, received - sent, 0);
            if (count <= 0) {
                return;
            }
            sent += count;
        }
    }
}
}

export void run_hello()
{
    auto result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    auto* netif = esp_netif_create_default_wifi_ap();
    ESP_ERROR_CHECK(netif ? ESP_OK : ESP_FAIL);
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    wifi_config_t config{};
    std::memcpy(config.ap.ssid, ssid, std::strlen(ssid));
    config.ap.ssid_len = std::strlen(ssid);
    std::memcpy(config.ap.password, password, std::strlen(password));
    config.ap.channel = 1;
    config.ap.max_connection = 1;
    config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_netif_ip_info_t ip{};
    ESP_ERROR_CHECK(esp_netif_get_ip_info(netif, &ip));
    ESP_LOGI(tag, "Connect to %s; TCP echo at " IPSTR ":%d", ssid, IP2STR(&ip.ip), port);

    const int server = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    ESP_ERROR_CHECK(server >= 0 ? ESP_OK : ESP_FAIL);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    ESP_ERROR_CHECK(bind(server, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(listen(server, 1) == 0 ? ESP_OK : ESP_FAIL);
    for (;;) {
        const int client = accept(server, nullptr, nullptr);
        if (client < 0) {
            ESP_LOGW(tag, "accept failed: %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        ESP_LOGI(tag, "Computer connected");
        serve_client(client);
        close(client);
        ESP_LOGI(tag, "Computer disconnected");
    }
}
