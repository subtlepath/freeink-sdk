#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "fake.h"

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
typedef enum { ESP_PARTITION_TYPE_APP = 0, ESP_PARTITION_TYPE_DATA = 1 } esp_partition_type_t;
typedef enum {
  ESP_PARTITION_SUBTYPE_DATA_OTA = 0x00,
  ESP_PARTITION_SUBTYPE_APP_OTA_0 = 0x10,
  ESP_PARTITION_SUBTYPE_APP_OTA_1 = 0x11,
  ESP_PARTITION_SUBTYPE_ANY = 0xff,
} esp_partition_subtype_t;
struct esp_partition_t {
  esp_partition_type_t type;
  esp_partition_subtype_t subtype;
  uint32_t address, size;
};
inline const esp_partition_t kOta0 = {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, 0x10000, 0x640000};
inline const esp_partition_t kOta1 = {ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, 0x650000, 0x640000};
inline const esp_partition_t kOtadata = {ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, 0xe000, 0x2000};

inline const esp_partition_t* esp_partition_find_first(esp_partition_type_t t, esp_partition_subtype_t s, const char*) {
  if (t == ESP_PARTITION_TYPE_APP && s == ESP_PARTITION_SUBTYPE_APP_OTA_0) return &kOta0;
  if (t == ESP_PARTITION_TYPE_APP && s == ESP_PARTITION_SUBTYPE_APP_OTA_1) return &kOta1;
  if (t == ESP_PARTITION_TYPE_DATA && s == ESP_PARTITION_SUBTYPE_DATA_OTA) return &kOtadata;
  return nullptr;
}
inline std::vector<uint8_t>* fakeBytes(const esp_partition_t* p) {
  if (p == &kOta0) return &fake::world().slot0;
  if (p == &kOta1) return &fake::world().slot1;
  return &fake::world().otadata;
}
inline esp_err_t esp_partition_read(const esp_partition_t* p, size_t off, void* dst, size_t n) {
  auto* b = fakeBytes(p);
  if (off + n > b->size()) return ESP_FAIL;
  memcpy(dst, b->data() + off, n);
  return ESP_OK;
}
inline esp_err_t esp_partition_erase_range(const esp_partition_t* p, size_t off, size_t n) {
  if (p->type == ESP_PARTITION_TYPE_APP) {
    ++fake::world().appErases;
    return ESP_OK;
  }
  ++fake::world().otadataErases;
  auto* b = fakeBytes(p);
  if (off + n > b->size()) return ESP_FAIL;
  memset(b->data() + off, 0xFF, n);
  return ESP_OK;
}
inline esp_err_t esp_partition_write(const esp_partition_t* p, size_t off, const void* src, size_t n) {
  if (p->type == ESP_PARTITION_TYPE_APP) {
    ++fake::world().appWrites;
    return ESP_OK;
  }
  ++fake::world().otadataWrites;
  auto* b = fakeBytes(p);
  if (off + n > b->size()) return ESP_FAIL;
  memcpy(b->data() + off, src, n);
  return ESP_OK;
}
