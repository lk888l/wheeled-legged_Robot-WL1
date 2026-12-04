#include "ota.h"
#include <string.h>

enum { HELLO = 1, BEGIN = 2, DATA = 3, FINISH = 4, RUN = 5 };
enum { OP_BYTES = 7, CRC_BYTES = 4, COMMIT_OFFSET = 28 };
static const uint8_t frame_magic[] = {'W','O','T','A'};
static const uint8_t image_magic[] = {'W','L','1','O','T','A','1',0};

static struct {
    uint8_t body[OP_BYTES + OTA_MAX_DATA + CRC_BYTES];
    size_t magic_count, count, expected;
} rx;

static struct {
    uint8_t header[OTA_HEADER_SIZE];
    uint8_t first_word[4];
    uint32_t next;
    int active;
    int flash_ready;
} session;

static uint32_t read32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void write32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8 * i));
}

static uint32_t crc32(const uint8_t *p, size_t n)
{
    static const uint32_t table[16] = {
        0x00000000, 0x1db71064, 0x3b6e20c8, 0x26d930ac,
        0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
        0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c,
        0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c
    };
    uint32_t c = UINT32_MAX;
    for (size_t i = 0; i < n; ++i) {
        c ^= p[i];
        c = (c >> 4) ^ table[c & 15];
        c = (c >> 4) ^ table[c & 15];
    }
    return ~c;
}

static int header_valid(const uint8_t *h)
{
    return h && !memcmp(h, image_magic, sizeof image_magic)
        && read32(h + 8) == OTA_BOARD_ID && read32(h + 12) == OTA_APP_START
        && read32(h + 16) >= OTA_CODE_OFFSET + 2u && read32(h + 16) <= OTA_SLOT_END - OTA_APP_START
        && crc32(h, 24) == read32(h + 24) && read32(h + COMMIT_OFFSET) == OTA_COMMIT;
}

static int vectors_valid(uint32_t sp, uint32_t reset, uint32_t size)
{
    const uint32_t pc = reset & ~UINT32_C(1);
    return sp > UINT32_C(0x20000000) && sp <= UINT32_C(0x20020000) && !(sp & 7u)
        && (reset & 1u) && pc >= OTA_APP_START + OTA_CODE_OFFSET && pc + 1u < OTA_APP_START + size;
}

static int payload_valid(const uint8_t *h)
{
    const uint32_t size = read32(h + 16);
    const uint8_t *p = ota_flash_view(OTA_APP_START, size);
    return p && vectors_valid(read32(p), read32(p + 4), size)
        && read32(p + OTA_TAG_OFFSET) == OTA_BOARD_ID && read32(p + OTA_TAG_OFFSET + 4) == OTA_APP_START
        && crc32(p, size) == read32(h + 20);
}

int ota_app_valid(void)
{
    const uint8_t *h = ota_flash_view(OTA_SLOT_START, OTA_HEADER_SIZE);
    return header_valid(h) && payload_valid(h);
}

static void cancel_session(void)
{
    session.active = 0;
    session.flash_ready = 0;
    session.next = 0;
}

static enum ota_status begin(const uint8_t *header)
{
    if (!header_valid(header)) return OTA_BAD_HEADER;
    if (session.active && !memcmp(session.header, header, OTA_HEADER_SIZE)) return OTA_OK;
    cancel_session();
    const uint8_t *installed = ota_flash_view(OTA_SLOT_START, OTA_HEADER_SIZE);
    if (installed && !memcmp(installed, header, OTA_HEADER_SIZE) && ota_app_valid()) {
        session.next = read32(header + 16);
        session.flash_ready = 1;
    }
    memcpy(session.header, header, OTA_HEADER_SIZE);
    session.active = 1;
    return OTA_OK;
}

static enum ota_status receive_data(uint32_t offset, const uint8_t *data, size_t n)
{
    if (!session.active) return OTA_NO_SESSION;
    const uint32_t size = read32(session.header + 16);
    if (!n || (offset & 3u) || offset > session.next || offset > size || n > size - offset ||
        (n != size - offset && (n & 3u))) return OTA_BAD_OFFSET;
    if (offset < session.next) {
        if (n > session.next - offset) return OTA_BAD_OFFSET;
        const uint8_t *previous = session.flash_ready ? ota_flash_view(OTA_APP_START + offset, n) : session.first_word;
        return previous && !memcmp(previous, data, n) ? OTA_OK : OTA_BAD_OFFSET;
    }

    if (!session.flash_ready) {
        /* A sender may split MSP and Reset_Handler into separate DATA frames.
         * Keep the old application until both incoming vectors pass validation. */
        if (offset == 0 && n == 4) {
            memcpy(session.first_word, data, 4);
            session.next = 4;
            return OTA_OK;
        }
        const uint32_t sp = read32(offset ? session.first_word : data);
        const uint32_t pc = read32(offset ? data : data + 4);
        if (!vectors_valid(sp, pc, size)) {
            session.next = 0;
            return OTA_BAD_IMAGE;
        }
        if (!ota_flash_erase() || !ota_flash_write(OTA_SLOT_START, session.header, COMMIT_OFFSET) ||
            (offset && !ota_flash_write(OTA_APP_START, session.first_word, 4))) {
            cancel_session();
            return OTA_FLASH_ERROR;
        }
        session.flash_ready = 1;
    }

    /* The parser owns a maximum-size block. Copy just a possible final partial
     * word so that no packet CRC byte becomes part of the Flash image. */
    const size_t aligned = n & ~(size_t)3;
    const uint32_t addr = OTA_APP_START + offset;
    int ok = !aligned || ota_flash_write(addr, data, aligned);
    if (ok && aligned < n) {
        uint8_t tail[4] = {0xff, 0xff, 0xff, 0xff};
        memcpy(tail, data + aligned, n - aligned);
        ok = ota_flash_write(addr + (uint32_t)aligned, tail, sizeof tail);
    }
    if (!ok) {
        cancel_session();
        return OTA_FLASH_ERROR;
    }
    session.next += (uint32_t)n;
    return OTA_OK;
}

static enum ota_status finish(uint32_t size)
{
    const uint8_t *installed = ota_flash_view(OTA_SLOT_START, OTA_HEADER_SIZE);
    if (session.active && (size != read32(session.header + 16) || size != session.next)) return OTA_BAD_OFFSET;
    /* FINISH may arrive again after the ACK was lost, including after reset. */
    if (header_valid(installed) && size == read32(installed + 16) && payload_valid(installed)) {
        session.next = size;
        return OTA_OK;
    }
    if (!session.active) return OTA_NO_SESSION;
    if (!installed || memcmp(installed, session.header, COMMIT_OFFSET) || !payload_valid(session.header)) {
        cancel_session();
        return OTA_BAD_IMAGE;
    }
    /* No valid marker is present before the whole programmed image passes. */
    const uint8_t *marker = session.header + COMMIT_OFFSET;
    if (!ota_flash_write(OTA_SLOT_START + COMMIT_OFFSET, marker, 4)) {
        cancel_session();
        return OTA_FLASH_ERROR;
    }
    const uint8_t *written = ota_flash_view(OTA_SLOT_START + COMMIT_OFFSET, 4);
    if (!written || memcmp(written, marker, 4)) {
        cancel_session();
        return OTA_FLASH_ERROR;
    }
    return OTA_OK;
}

static void dispatch(void)
{
    const uint8_t op = rx.body[0];
    const uint32_t arg = read32(rx.body + 1);
    const size_t n = rx.expected - OP_BYTES - CRC_BYTES;
    const uint8_t *data = rx.body + OP_BYTES;
    enum ota_status status = OTA_BAD_REQUEST;
    if (op & 0x80u) return;
    switch (op) {
    case HELLO: if (!arg && !n) status = OTA_OK; break;
    case BEGIN: if (!arg && n == OTA_HEADER_SIZE) status = begin(data); break;
    case DATA: status = receive_data(arg, data, n); break;
    case FINISH: if (!n) status = finish(arg); break;
    case RUN:
        if (!arg && !n) {
            status = ota_app_valid() ? OTA_OK : OTA_BAD_IMAGE;
            if (status == OTA_OK) session.next = read32(ota_flash_view(OTA_SLOT_START + 16, 4));
        }
        break;
    }

    uint8_t reply[4 + OP_BYTES + 5 + CRC_BYTES];
    memcpy(reply, frame_magic, 4);
    reply[4] = op | 0x80u;
    write32(reply + 5, arg);
    reply[9] = 5;
    reply[10] = 0;
    reply[11] = (uint8_t)status;
    write32(reply + 12, session.next);
    write32(reply + 16, crc32(reply + 4, 12));
    ota_send(reply, sizeof reply);
    if (op == RUN && status == OTA_OK) ota_run();
}

void ota_rx_timeout(void)
{
    rx.magic_count = rx.count = rx.expected = 0;
}

void ota_reset(void)
{
    ota_rx_timeout();
    cancel_session();
}

void ota_rx(uint8_t byte)
{
    if (rx.magic_count < sizeof frame_magic) {
        if (byte == frame_magic[rx.magic_count]) ++rx.magic_count;
        else rx.magic_count = byte == frame_magic[0] ? 1u : 0u;
        return;
    }
    rx.body[rx.count++] = byte;
    if (rx.count == OP_BYTES) {
        const unsigned length = rx.body[5] | ((unsigned)rx.body[6] << 8);
        if (length > OTA_MAX_DATA) ota_rx_timeout();
        else rx.expected = OP_BYTES + length + CRC_BYTES;
    }
    if (rx.expected && rx.count == rx.expected) {
        if (crc32(rx.body, rx.count - CRC_BYTES) == read32(rx.body + rx.count - CRC_BYTES)) dispatch();
        ota_rx_timeout();
    }
}
