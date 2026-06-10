#include "calib.h"

#include "esp_check.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "calib";
static const char *NVS_NS = "adf_calib";

esp_err_t calib_load(calib_geometry_t *out)
{
    nvs_handle_t h;
    out->valid = false;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK; /* never calibrated; out->valid stays false */
    }
    ESP_RETURN_ON_ERROR(err, TAG, "nvs open");

    size_t len = sizeof(calib_geometry_t);
    err = nvs_get_blob(h, "geometry", out, &len);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        out->valid = false;
        return ESP_OK;
    }
    return err;
}

esp_err_t calib_store(const calib_geometry_t *g)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs open");
    esp_err_t err = nvs_set_blob(h, "geometry", g, sizeof(*g));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t calib_autocal_listen_start(void)
{
    /* TODO(stage 5): spawn a task that taps capture frames and runs
     * adf_matched_filter against the shared chirp template; on detection,
     * compute per-pair TDOAs and report the peer bearing to the host. */
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t calib_autocal_listen_stop(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}
