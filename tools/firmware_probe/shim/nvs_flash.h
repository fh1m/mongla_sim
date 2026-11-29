#pragma once
#include <cstddef>
using esp_err_t = int;
enum { ESP_OK=0, ESP_ERR_NVS_NO_FREE_PAGES=1, ESP_ERR_NVS_NEW_VERSION_FOUND=2 };
inline int nvs_flash_init(){return ESP_OK;}
inline int nvs_flash_erase(){return -1;}
struct nvs_stats_t { size_t free_entries, used_entries, total_entries; };
inline int nvs_get_stats(const char*, nvs_stats_t*) { return -1; } // unavailable, not measured
