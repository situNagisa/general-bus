module;

#include <cstdint>
#include <algorithm>
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdlib>
#include <cstring>
#include "esp_log.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

export module asr_bt;

namespace {
constexpr auto tag = "hello-asr";
constexpr auto name = "gbus-hello-asr";
const ble_uuid128_t service_uuid = BLE_UUID128_INIT(
    0x01, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
    0x88, 0x4c, 0xc1, 0x48, 0x03, 0x00, 0x75, 0x67);
const ble_uuid128_t audio_uuid = BLE_UUID128_INIT(
    0x02, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
    0x88, 0x4c, 0xc1, 0x48, 0x03, 0x00, 0x75, 0x67);
std::uint8_t own_address_type;
std::uint16_t value_handle;
std::uint16_t connection = BLE_HS_CONN_HANDLE_NONE;
bool subscribed;
portMUX_TYPE audio_lock = portMUX_INITIALIZER_UNLOCKED;
std::uint8_t pending[244];
int pending_size;
std::uint16_t payload_limit = 244;
ble_npl_event audio_event;

void deliver(ble_npl_event*)
{
    std::uint8_t packet[244];
    portENTER_CRITICAL(&audio_lock);
    const int size = pending_size;
    std::memcpy(packet, pending, size);
    pending_size = 0;
    portEXIT_CRITICAL(&audio_lock);
    if (!subscribed || size == 0 || size > ble_att_mtu(connection) - 3) {
        return;
    }
    auto* buffer = ble_hs_mbuf_from_flat(packet, size);
    if (buffer) {
        // NimBLE owns buffer regardless of the notification result.
        ble_gatts_notify_custom(connection, value_handle, buffer);
    }
}

void check(int result)
{
    if (result != 0) {
        ESP_LOGE(tag, "NimBLE error: %d", result);
        std::abort();
    }
}

int access(std::uint16_t, std::uint16_t, ble_gatt_access_ctxt*, void*)
{
    return BLE_ATT_ERR_READ_NOT_PERMITTED;
}

ble_gatt_chr_def characteristics[2]{};
ble_gatt_svc_def services[2]{};
void advertise();

int gap_event(ble_gap_event* event, void*)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            advertise();
        } else {
            subscribed = false;
            connection = event->connect.conn_handle;
            ble_gap_upd_params params{};
            params.itvl_min = 12;
            params.itvl_max = 24;
            params.supervision_timeout = 400;
            ble_gap_update_params(connection, &params);
            ESP_LOGI(tag, "Computer connected");
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        subscribed = false;
        connection = BLE_HS_CONN_HANDLE_NONE;
        portENTER_CRITICAL(&audio_lock);
        payload_limit = 244;
        portEXIT_CRITICAL(&audio_lock);
        ESP_LOGI(tag, "Computer disconnected");
        advertise();
        break;
    case BLE_GAP_EVENT_MTU:
        portENTER_CRITICAL(&audio_lock);
        payload_limit = std::min<int>(244, event->mtu.value - 3);
        portEXIT_CRITICAL(&audio_lock);
        ESP_LOGI(tag, "ATT MTU: %u", event->mtu.value);
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == value_handle) {
            subscribed = event->subscribe.cur_notify;
            portENTER_CRITICAL(&audio_lock);
            payload_limit = subscribed ? std::min<int>(244, ble_att_mtu(connection) - 3) : 244;
            portEXIT_CRITICAL(&audio_lock);
        }
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

void advertise()
{
    ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &service_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    check(ble_gap_adv_set_fields(&fields));
    ble_hs_adv_fields response{};
    response.name = reinterpret_cast<const std::uint8_t*>(name);
    response.name_len = std::strlen(name);
    response.name_is_complete = 1;
    check(ble_gap_adv_rsp_set_fields(&response));
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    check(ble_gap_adv_start(own_address_type, nullptr, BLE_HS_FOREVER,
                            &params, gap_event, nullptr));
    ESP_LOGI(tag, "Advertising as %s", name);
}

void sync()
{
    check(ble_hs_util_ensure_addr(0));
    check(ble_hs_id_infer_auto(0, &own_address_type));
    advertise();
}

void host_task(void*)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}
}

export void start_bt()
{
    ESP_ERROR_CHECK(nimble_port_init());
    ble_npl_event_init(&audio_event, deliver, nullptr);
    ble_svc_gap_init();
    ble_svc_gatt_init();
    check(ble_svc_gap_device_name_set(name));
    characteristics[0].uuid = &audio_uuid.u;
    characteristics[0].access_cb = access;
    characteristics[0].flags = BLE_GATT_CHR_F_NOTIFY;
    characteristics[0].val_handle = &value_handle;
    services[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
    services[0].uuid = &service_uuid.u;
    services[0].characteristics = characteristics;
    check(ble_gatts_count_cfg(services));
    check(ble_gatts_add_svcs(services));
    ble_hs_cfg.sync_cb = sync;
    nimble_port_freertos_init(host_task);
}

export void publish_audio(std::uint32_t index, const std::uint8_t* pcm, int samples)
{
    portENTER_CRITICAL(&audio_lock);
    const int count = std::min(samples, (payload_limit - 4) / 2);
    for (int i = 0; i < 4; ++i) pending[i] = static_cast<std::uint8_t>(index >> (8 * i));
    std::memcpy(pending + 4, pcm, count * 2);
    pending_size = 4 + count * 2;
    portEXIT_CRITICAL(&audio_lock);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &audio_event);
}

export int audio_samples_per_block()
{
    portENTER_CRITICAL(&audio_lock);
    const int samples = (payload_limit - 4) / 2;
    portEXIT_CRITICAL(&audio_lock);
    return samples;
}
