#ifndef WL1_BOOTLOADER_OTA_H
#define WL1_BOOTLOADER_OTA_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OTA_SLOT_START  UINT32_C(0x08008000)
#define OTA_APP_START   UINT32_C(0x08008200)
#define OTA_SLOT_END    UINT32_C(0x08060000)
#define OTA_BOARD_ID    UINT32_C(0x46314c57)
#define OTA_COMMIT      UINT32_C(0x314b4f57)
#define OTA_TAG_OFFSET  0x200u
#define OTA_CODE_OFFSET (OTA_TAG_OFFSET + 8u)
#define OTA_HEADER_SIZE 32u
#define OTA_MAX_DATA    256u

enum ota_status {
    OTA_OK = 0, OTA_BAD_REQUEST = 1, OTA_BAD_HEADER = 2, OTA_NO_SESSION = 3,
    OTA_BAD_OFFSET = 4, OTA_BAD_IMAGE = 5, OTA_FLASH_ERROR = 6
};

/* The platform must erase only sectors 2..6, starting with sector 2. Writes
 * here are 4-byte aligned and padded to a whole word on the last block. */
int ota_flash_erase(void);
int ota_flash_write(uint32_t addr, const uint8_t *data, size_t length);
const uint8_t *ota_flash_view(uint32_t addr, size_t length);
void ota_send(const uint8_t *data, size_t length);
void ota_run(void);

int ota_app_valid(void);
void ota_rx(uint8_t byte);
void ota_rx_timeout(void);
/* Equivalent to a reset of volatile protocol state. Flash stays intact. */
void ota_reset(void);

#ifdef __cplusplus
}
#endif
#endif
