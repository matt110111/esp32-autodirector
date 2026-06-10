#include "reporter.h"

#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

static const char *TAG = "reporter";

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_CONNECT_TIMEOUT_MS 20000

static EventGroupHandle_t s_wifi_events;
static int s_sock = -1;
static struct sockaddr_in s_dest;
static reporter_cfg_t s_cfg;
static uint32_t s_seq;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id,
                               void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        esp_wifi_connect(); /* simple persistent retry */
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static esp_err_t wifi_start_sta(void)
{
    s_wifi_events = xEventGroupCreate();

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "wifi init");

    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                   wifi_event_handler, NULL),
        TAG, "handler");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                   wifi_event_handler, NULL),
        TAG, "handler");

    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid, CONFIG_ADF_WIFI_SSID, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, CONFIG_ADF_WIFI_PASSWORD,
            sizeof(wc.sta.password));

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_events, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE,
        pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));
    ESP_RETURN_ON_FALSE(bits & WIFI_CONNECTED_BIT, ESP_ERR_TIMEOUT, TAG,
                        "wifi connect timeout");
    return ESP_OK;
}

esp_err_t reporter_init(const reporter_cfg_t *cfg)
{
    s_cfg = *cfg;
    ESP_RETURN_ON_ERROR(wifi_start_sta(), TAG, "wifi");

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    ESP_RETURN_ON_FALSE(s_sock >= 0, ESP_FAIL, TAG, "socket");

    memset(&s_dest, 0, sizeof(s_dest));
    s_dest.sin_family = AF_INET;
    s_dest.sin_port = htons(cfg->host_port);
    s_dest.sin_addr.s_addr = inet_addr(cfg->host_ip);
    return ESP_OK;
}

esp_err_t reporter_send(const report_t *r)
{
    char buf[256];
    int len;
    const int64_t t_ms = esp_timer_get_time() / 1000;

    if (r->bearing2_deg >= 0.0f) {
        len = snprintf(buf, sizeof(buf),
                       "{\"unit\":\"%s\",\"seq\":%lu,\"t_ms\":%lld,"
                       "\"bearing_deg\":%.1f,\"bearing2_deg\":%.1f,"
                       "\"conf\":%.2f,\"vad\":%d,\"level_db\":%.1f}",
                       s_cfg.unit_id, (unsigned long)s_seq++, (long long)t_ms,
                       (double)r->bearing_deg, (double)r->bearing2_deg,
                       (double)r->confidence, r->vad ? 1 : 0,
                       (double)r->level_db);
    } else {
        len = snprintf(buf, sizeof(buf),
                       "{\"unit\":\"%s\",\"seq\":%lu,\"t_ms\":%lld,"
                       "\"bearing_deg\":%.1f,"
                       "\"conf\":%.2f,\"vad\":%d,\"level_db\":%.1f}",
                       s_cfg.unit_id, (unsigned long)s_seq++, (long long)t_ms,
                       (double)r->bearing_deg, (double)r->confidence,
                       r->vad ? 1 : 0, (double)r->level_db);
    }
    if (len <= 0 || len >= (int)sizeof(buf)) {
        return ESP_FAIL;
    }
    ssize_t sent = sendto(s_sock, buf, (size_t)len, 0,
                          (struct sockaddr *)&s_dest, sizeof(s_dest));
    return (sent == len) ? ESP_OK : ESP_FAIL;
}
