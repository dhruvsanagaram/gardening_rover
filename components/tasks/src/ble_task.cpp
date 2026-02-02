#include "ble_task.hpp"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"

#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char* TAG = "ble_task";

// ================================
// GATT UUIDs (custom 128-bit)
// ================================
static const ble_uuid128_t UUID_SVC = BLE_UUID128_INIT(
    0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static const ble_uuid128_t UUID_CHR_DATA = BLE_UUID128_INIT(
    0xf1, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static const ble_uuid128_t UUID_CHR_CTRL = BLE_UUID128_INIT(
    0xf2, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static const ble_uuid128_t UUID_CHR_STATUS = BLE_UUID128_INIT(
    0xf3, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

enum CtrlCmd : uint8_t {
  START_FULL        = 0x01,
  STOP              = 0x02,
  SET_OFFSET        = 0x03,
  START_FROM_OFFSET = 0x04,
  START_TAIL        = 0x05,
  GET_INFO          = 0x06,
};

static uint16_t g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t g_attr_data_handle = 0;
static uint16_t g_attr_status_handle = 0;

static bool g_data_notify_enabled = false;
static bool g_status_notify_enabled = false;

static volatile bool g_streaming = false;
static volatile bool g_tail_mode = false;
static volatile uint32_t g_offset = 0;

static uint32_t now_ms() {
  return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static uint32_t load_u32_le(const uint8_t* p) {
  return (uint32_t)p[0] |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

static int status_notify_str(const char* s) {
  if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE || !g_status_notify_enabled) return 0;
  struct os_mbuf* om = ble_hs_mbuf_from_flat(s, (uint16_t)strlen(s));
  if (!om) return BLE_HS_ENOMEM;
  return ble_gatts_notify_custom(g_conn_handle, g_attr_status_handle, om);
}

static int status_notify_fmt(const char* prefix, uint32_t a, uint32_t b) {
  char buf[96];
  snprintf(buf, sizeof(buf), "%s a=%u b=%u t=%u", prefix, (unsigned)a, (unsigned)b, (unsigned)now_ms());
  return status_notify_str(buf);
}

static uint32_t file_size_bytes(const char* path) {
  FILE* f = fopen(path, "rb");
  if (!f) return 0;
  fseek(f, 0, SEEK_END);
  long sz = ftell(f);
  fclose(f);
  return (sz < 0) ? 0 : (uint32_t)sz;
}

static int try_notify_data(const uint8_t* data, uint16_t len) {
  if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE || !g_data_notify_enabled) return 0;
  struct os_mbuf* om = ble_hs_mbuf_from_flat(data, len);
  if (!om) return BLE_HS_ENOMEM;
  return ble_gatts_notify_custom(g_conn_handle, g_attr_data_handle, om);
}

static int gatt_chr_access_cb(uint16_t conn_handle,
                              uint16_t attr_handle,
                              struct ble_gatt_access_ctxt* ctxt,
                              void* /*arg*/) {
  (void)conn_handle;
  (void)attr_handle;

  if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
    return BLE_ATT_ERR_UNLIKELY;
  }

  // Pull bytes out of mbuf
  uint8_t buf[32];
  int rc = os_mbuf_copydata(ctxt->om, 0, sizeof(buf), buf);
  if (rc != 0) return BLE_ATT_ERR_UNLIKELY;

  uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
  if (len < 1) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;

  uint8_t cmd = buf[0];
  switch (cmd) {
    case START_FULL:
      g_offset = 0;
      g_tail_mode = false;
      g_streaming = true;
      status_notify_str("OK START_FULL");
      break;

    case STOP:
      g_streaming = false;
      g_tail_mode = false;
      status_notify_str("OK STOP");
      break;

    case SET_OFFSET:
      if (len < 1 + 4) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
      g_offset = load_u32_le(&buf[1]);
      status_notify_fmt("OK SET_OFFSET", g_offset, 0);
      break;

    case START_FROM_OFFSET:
      g_tail_mode = false;
      g_streaming = true;
      status_notify_fmt("OK START_FROM_OFFSET", g_offset, 0);
      break;

    case START_TAIL:
      g_tail_mode = true;
      g_streaming = true;
      status_notify_str("OK START_TAIL");
      break;

    case GET_INFO: {
      const uint32_t sz = file_size_bytes("/spiffs/run.csv");
      status_notify_fmt("INFO", sz, g_offset);
      break;
    }

    default:
      status_notify_str("ERR unknown cmd");
      return BLE_ATT_ERR_UNLIKELY;
  }

  return 0;
}


static const struct ble_gatt_svc_def gatt_svcs[] = {
  {
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = &UUID_SVC.u,
    .characteristics = (struct ble_gatt_chr_def[]) {
      {
        // DATA notify
        .uuid = &UUID_CHR_DATA.u,
        .access_cb = nullptr,
        .flags = BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &g_attr_data_handle,
      },
      {
        // CTRL write
        .uuid = &UUID_CHR_CTRL.u,
        .access_cb = gatt_chr_access_cb,
        .flags = BLE_GATT_CHR_F_WRITE,
      },
      {
        // STATUS notify
        .uuid = &UUID_CHR_STATUS.u,
        .access_cb = nullptr,
        .flags = BLE_GATT_CHR_F_NOTIFY,
        .val_handle = &g_attr_status_handle,
      },
      {
        0,
      }
    }
  },
  {
    0,
  }
};

static void start_advertising();

static int gap_event_cb(struct ble_gap_event* event, void* /*arg*/) {
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
      if (event->connect.status == 0) {
        g_conn_handle = event->connect.conn_handle;
        g_data_notify_enabled = false;
        g_status_notify_enabled = false;
        status_notify_str("CONNECTED");
        ESP_LOGI(TAG, "connected: handle=%u", (unsigned)g_conn_handle);
      } else {
        ESP_LOGW(TAG, "connect failed; status=%d", event->connect.status);
        g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        start_advertising();
      }
      return 0;

    case BLE_GAP_EVENT_DISCONNECT:
      ESP_LOGI(TAG, "disconnect; reason=%d", event->disconnect.reason);
      g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
      g_data_notify_enabled = false;
      g_status_notify_enabled = false;
      g_streaming = false;
      g_tail_mode = false;
      start_advertising();
      return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
      // Track CCCD changes (notify enable/disable)
      if (event->subscribe.attr_handle == g_attr_data_handle) {
        g_data_notify_enabled = event->subscribe.cur_notify;
        ESP_LOGI(TAG, "DATA notify %s", g_data_notify_enabled ? "ENABLED" : "DISABLED");
      } else if (event->subscribe.attr_handle == g_attr_status_handle) {
        g_status_notify_enabled = event->subscribe.cur_notify;
        ESP_LOGI(TAG, "STATUS notify %s", g_status_notify_enabled ? "ENABLED" : "DISABLED");
      }
      return 0;

    case BLE_GAP_EVENT_MTU:
      ESP_LOGI(TAG, "MTU updated: %u", (unsigned)event->mtu.value);
      return 0;

    default:
      return 0;
  }
}

static void start_advertising() {
  struct ble_gap_adv_params adv_params;
  memset(&adv_params, 0, sizeof(adv_params));
  adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
  adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

  struct ble_hs_adv_fields fields;
  memset(&fields, 0, sizeof(fields));

  const char* name = ble_svc_gap_device_name();
  fields.name = (uint8_t*)name;
  fields.name_len = (uint8_t)strlen(name);
  fields.name_is_complete = 1;

  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

  // Advertise our 128-bit service UUID
  fields.uuids128 = (ble_uuid128_t*)&UUID_SVC;
  fields.num_uuids128 = 1;
  fields.uuids128_is_complete = 1;

  int rc = ble_gap_adv_set_fields(&fields);
  if (rc != 0) {
    ESP_LOGE(TAG, "ble_gap_adv_set_fields rc=%d", rc);
    return;
  }

  rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, nullptr, BLE_HS_FOREVER,
                         &adv_params, gap_event_cb, nullptr);
  if (rc != 0) {
    ESP_LOGE(TAG, "ble_gap_adv_start rc=%d", rc);
  } else {
    ESP_LOGI(TAG, "advertising started");
  }
}

static void on_sync_cb() {
  ble_hs_id_infer_auto(0, nullptr);
  start_advertising();
}

static void stream_file_once(FILE* f, uint16_t max_chunk) {
  if (!f) return;

  if (fseek(f, (long)g_offset, SEEK_SET) != 0) {
    status_notify_str("ERR fseek");
    g_streaming = false;
    return;
  }

  static uint8_t buf[256];
  uint16_t want = max_chunk;
  if (want > sizeof(buf)) want = sizeof(buf);

  size_t n = fread(buf, 1, want, f);
  if (n == 0) {
    // EOF
    if (!g_tail_mode) {
      status_notify_fmt("EOF", file_size_bytes("/spiffs/run.csv"), g_offset);
      g_streaming = false;
    }
    return;
  }

  int rc = try_notify_data(buf, (uint16_t)n);
  if (rc == BLE_HS_ENOMEM || rc == BLE_HS_EBUSY) {
    vTaskDelay(pdMS_TO_TICKS(10));
    rc = try_notify_data(buf, (uint16_t)n);
  }
  if (rc != 0) {
    status_notify_fmt("WARN notify_rc", (uint32_t)rc, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    return;
  }

  g_offset += (uint32_t)n;
}

static void ble_task(void* arg) {
  (void)arg;

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ESP_ERROR_CHECK(nvs_flash_init());
  }

  ESP_ERROR_CHECK(esp_nimble_hci_and_controller_init());
  nimble_port_init();

  ble_svc_gap_init();
  ble_svc_gatt_init();
  ble_svc_gap_device_name_set("gardening-rover");

  int rc = ble_gatts_count_cfg(gatt_svcs);
  if (rc != 0) ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);

  rc = ble_gatts_add_svcs(gatt_svcs);
  if (rc != 0) ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);

  ble_hs_cfg.sync_cb = on_sync_cb;

  nimble_port_freertos_init([](void*) {
    nimble_port_run();
    nimble_port_freertos_deinit();
  });

  ESP_LOGI(TAG, "BLE init done; waiting for connections");

  while (true) {
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!g_streaming) continue;
    if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE) continue;
    if (!g_data_notify_enabled) continue;

    if (g_tail_mode && g_offset == 0) {
      g_offset = file_size_bytes("/spiffs/run.csv");
      status_notify_fmt("TAIL start_at", g_offset, 0);
    }

    uint16_t mtu = ble_att_mtu(g_conn_handle);
    uint16_t chunk = (mtu > 3) ? (uint16_t)(mtu - 3) : 20;
    if (chunk > 200) chunk = 200;
    if (chunk < 20)  chunk = 20;

    FILE* f = fopen("/spiffs/run.csv", "rb");
    if (!f) {
      status_notify_str("ERR open /spiffs/run.csv");
      g_streaming = false;
      continue;
    }

    stream_file_once(f, chunk);

    fclose(f);

    if (g_tail_mode) {
      vTaskDelay(pdMS_TO_TICKS(40));
    }
  }
}

namespace tasks {

void start_ble_task(const rtos::Ipc& /*ipc*/) {
  xTaskCreatePinnedToCore(ble_task, "ble_task", 8192, nullptr, 10, nullptr, 1 /* core 1 */);
}

}
