module;

#include <cstdint>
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

export module stream_bt;

namespace {
constexpr auto tag = "hello-stream";
constexpr auto name = "gbus-hello-stream";
const ble_uuid128_t service_uuid = BLE_UUID128_INIT(
    0x01, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
    0x88, 0x4c, 0xc1, 0x48, 0x01, 0x00, 0x75, 0x67);
const ble_uuid128_t echo_uuid = BLE_UUID128_INIT(
    0x02, 0x00, 0x00, 0x00, 0x42, 0x75, 0x73, 0x9a,
    0x88, 0x4c, 0xc1, 0x48, 0x01, 0x00, 0x75, 0x67);
std::uint8_t own_address_type;
std::uint8_t value[20];
std::uint16_t value_length;
std::uint16_t value_handle;
bool subscribed;

void check(int result)
{
    if (result != 0) {
        ESP_LOGE(tag, "NimBLE error: %d", result);
        std::abort();
    }
}

int access(std::uint16_t connection, std::uint16_t, ble_gatt_access_ctxt* context, void*)
{
    if (context->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }
    if (!subscribed) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (OS_MBUF_PKTLEN(context->om) > sizeof(value)) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (ble_hs_mbuf_to_flat(context->om, value, sizeof(value), &value_length) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    auto* reply = ble_hs_mbuf_from_flat(value, value_length);
    if (!reply) {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    // NimBLE consumes reply even when notification submission fails.
    return ble_gatts_notify_custom(connection, value_handle, reply) == 0
        ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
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
            ESP_LOGI(tag, "Computer connected");
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        subscribed = false;
        ESP_LOGI(tag, "Computer disconnected");
        advertise();
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == value_handle) {
            subscribed = event->subscribe.cur_notify;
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
    ble_svc_gap_init();
    ble_svc_gatt_init();
    check(ble_svc_gap_device_name_set(name));
    characteristics[0].uuid = &echo_uuid.u;
    characteristics[0].access_cb = access;
    characteristics[0].flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY;
    characteristics[0].val_handle = &value_handle;
    services[0].type = BLE_GATT_SVC_TYPE_PRIMARY;
    services[0].uuid = &service_uuid.u;
    services[0].characteristics = characteristics;
    check(ble_gatts_count_cfg(services));
    check(ble_gatts_add_svcs(services));
    ble_hs_cfg.sync_cb = sync;
    nimble_port_freertos_init(host_task);
}
