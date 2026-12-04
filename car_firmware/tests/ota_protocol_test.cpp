#include "ota.h"
#include "test_check.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <span>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using Bytes = std::vector<uint8_t>;
using View = std::span<const uint8_t>;
constexpr uint8_t hello = 1, begin = 2, data = 3, finish = 4, run = 5;
constexpr uint32_t flash_base = 0x08000000;
static std::array<uint8_t, 512u * 1024u> flash;
static Bytes reply;
static bool ran, stdio_mode;
static int erases, writes, fail_write;
static bool fail_erase;

static uint32_t crc32(View bytes)
{
    uint32_t crc = UINT32_MAX;
    for (auto byte : bytes) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
    }
    return ~crc;
}

static uint32_t word(View bytes, size_t offset)
{
    uint32_t value = 0;
    for (int i = 0; i < 4; ++i) value |= uint32_t(bytes[offset + i]) << (8 * i);
    return value;
}

static void set_word(Bytes& bytes, size_t offset, uint32_t value)
{
    for (int i = 0; i < 4; ++i) bytes.at(offset + i) = static_cast<uint8_t>(value >> (8 * i));
}

extern "C" const uint8_t *ota_flash_view(uint32_t addr, size_t size)
{
    CHECK(addr >= OTA_SLOT_START && addr <= OTA_SLOT_END && size <= OTA_SLOT_END - addr);
    return flash.data() + (addr - flash_base);
}

extern "C" int ota_flash_write(uint32_t addr, const uint8_t *p, size_t n)
{
    CHECK(!(addr & 3) && !(n & 3) && n);
    (void)ota_flash_view(addr, n);
    const bool fail = ++writes == fail_write;
    for (size_t i = 0; i < (fail ? n / 2 : n); ++i) {
        auto& value = flash[addr - flash_base + i];
        CHECK((value & p[i]) == p[i]); // STM32 can only clear erased bits.
        value &= p[i];
    }
    return !fail;
}

extern "C" int ota_flash_erase()
{
    ++erases;
    std::fill(flash.begin() + (OTA_SLOT_START - flash_base),
              flash.begin() + (OTA_SLOT_END - flash_base), uint8_t(0xff));
    return !fail_erase;
}

extern "C" void ota_send(const uint8_t *p, size_t n)
{
    if (stdio_mode) {
        CHECK(std::fwrite(p, 1, n, stdout) == n);
        CHECK(std::fflush(stdout) == 0);
    } else {
        CHECK(reply.empty()); // At most one response per request.
        reply.assign(p, p + n);
    }
}

extern "C" void ota_run()
{
    CHECK(stdio_mode || (!reply.empty() && reply.at(11) == OTA_OK));
    ran = true;
}

static Bytes make_image(size_t size = 771)
{
    Bytes image(size);
    for (size_t i = 0; i < size; ++i) image[i] = static_cast<uint8_t>(i * 21);
    set_word(image, 0, 0x20020000);
    set_word(image, 4, OTA_APP_START + OTA_CODE_OFFSET + 1);
    set_word(image, OTA_TAG_OFFSET, OTA_BOARD_ID);
    set_word(image, OTA_TAG_OFFSET + 4, OTA_APP_START);
    return image;
}

static Bytes header(View image)
{
    Bytes h(32);
    std::memcpy(h.data(), "WL1OTA1", 8);
    set_word(h, 8, OTA_BOARD_ID);
    set_word(h, 12, OTA_APP_START);
    set_word(h, 16, static_cast<uint32_t>(image.size()));
    set_word(h, 20, crc32(image));
    set_word(h, 24, crc32(View(h).first(24)));
    set_word(h, 28, OTA_COMMIT);
    return h;
}

static Bytes frame(uint8_t op, uint32_t arg, View payload = {})
{
    Bytes f(15 + payload.size());
    std::memcpy(f.data(), "WOTA", 4);
    f[4] = op;
    set_word(f, 5, arg);
    f[9] = static_cast<uint8_t>(payload.size());
    f[10] = static_cast<uint8_t>(payload.size() >> 8);
    std::copy(payload.begin(), payload.end(), f.begin() + 11);
    set_word(f, 11 + payload.size(), crc32(View(f).subspan(4, 7 + payload.size())));
    return f;
}

static void feed(View bytes)
{
    for (auto byte : bytes) ota_rx(byte);
}

static uint32_t request(uint8_t op, uint32_t arg = 0, View payload = {}, uint8_t expected = OTA_OK)
{
    reply.clear();
    feed(frame(op, arg, payload));
    CHECK(reply.size() == 20 && !std::memcmp(reply.data(), "WOTA", 4));
    CHECK(reply[4] == (op | 0x80) && word(reply, 5) == arg);
    CHECK(reply[9] == 5 && reply[10] == 0 && reply[11] == expected);
    CHECK(word(reply, 16) == crc32(View(reply).subspan(4, 12)));
    return word(reply, 12);
}

static void transmit(View image, size_t offset = 0)
{
    while (offset < image.size()) {
        const auto block = image.subspan(offset, std::min<size_t>(256, image.size() - offset));
        CHECK(request(data, static_cast<uint32_t>(offset), block) == offset + block.size());
        offset += block.size();
    }
}

static void setup()
{
    ota_reset();
    flash.fill(0x51); // Guard values in bootloader, padding and parameter journal.
    erases = writes = fail_write = 0;
    fail_erase = ran = false;
    reply.clear();
}

static void check_parser()
{
    setup();
    const auto good = frame(hello, 0);
    CHECK(word(good, 11) == 0x3b1bd4cau); // Constant from Python zlib.
    for (size_t n = 1; n < good.size(); ++n) {
        feed(View(good).first(n));
        ota_rx_timeout();
        CHECK(request(hello) == 0);
        reply.clear();
    }
    auto damaged = good;
    damaged.back() ^= 1;
    feed(damaged);
    CHECK(reply.empty());
    auto oversized = good;
    oversized[10] = 2;
    feed(oversized);
    feed(Bytes{'W','W','O','W'}); // Overlapping prefix with a valid request.
    CHECK(request(hello) == 0);
    CHECK(request(0x10, 11, {}, OTA_BAD_REQUEST) == 0);
    CHECK(request(hello, 1, {}, OTA_BAD_REQUEST) == 0);
    CHECK(request(run, 0, {}, OTA_BAD_IMAGE) == 0 && !ran);
    CHECK(request(data, 0, Bytes(4), OTA_NO_SESSION) == 0 && !erases);
}

static void check_headers_and_vectors()
{
    setup();
    auto image = make_image();
    const auto original = header(image);
    for (size_t i : {0u, 8u, 12u, 16u, 24u, 28u}) {
        auto h = original;
        set_word(h, i, UINT32_MAX);
        if (i < 24) set_word(h, 24, crc32(View(h).first(24)));
        CHECK(request(begin, 0, h, OTA_BAD_HEADER) == 0);
    }
    CHECK(request(begin, 0, original) == 0);
    for (auto sp : {0x20000000u, 0x20020008u, 0x2001fffeu}) {
        auto changed = image;
        set_word(changed, 0, sp);
        CHECK(request(data, 0, View(changed).first(8), OTA_BAD_IMAGE) == 0);
    }
    for (auto pc : {OTA_APP_START - 1, OTA_APP_START + 1, OTA_APP_START + 0x100, OTA_SLOT_END + 1, UINT32_MAX}) {
        auto changed = image;
        set_word(changed, 4, pc);
        CHECK(request(data, 0, View(changed).first(8), OTA_BAD_IMAGE) == 0);
    }
    CHECK(!erases);
}

static void check_slot_boundaries()
{
    for (size_t size : {OTA_CODE_OFFSET + 2, OTA_SLOT_END - OTA_APP_START - 1, OTA_SLOT_END - OTA_APP_START}) {
        setup();
        const auto image = make_image(size);
        CHECK(request(begin, 0, header(image)) == 0);
        transmit(image);
        CHECK(request(finish, size) == size && ota_app_valid());
        CHECK(flash.at(OTA_SLOT_END - flash_base) == 0x51);
    }
}

static void check_transfer()
{
    setup();
    const auto image = make_image();
    const auto h = header(image);
    const View raw(image);
    CHECK(request(begin, 0, h) == 0);
    CHECK(request(data, 0, raw.first(4)) == 4 && !erases);
    CHECK(request(begin, 0, h) == 4);
    CHECK(request(data, 0, raw.first(4)) == 4);
    CHECK(request(data, 4, raw.subspan(4, 252)) == 256 && erases == 1 && !ota_app_valid());
    CHECK(request(begin, 0, h) == 256);
    CHECK(request(data, 0, raw.first(256)) == 256);
    CHECK(request(data, 252, raw.subspan(252, 8), OTA_BAD_OFFSET) == 256);
    CHECK(request(data, 256, raw.subspan(256, 3), OTA_BAD_OFFSET) == 256);
    CHECK(request(data, UINT32_MAX, raw.first(4), OTA_BAD_OFFSET) == 256);
    CHECK(request(data, 0, Bytes(4), OTA_BAD_OFFSET) == 256);
    CHECK(request(finish, image.size(), {}, OTA_BAD_OFFSET) == 256);
    transmit(image, 256);
    CHECK(!ota_app_valid());
    CHECK(request(finish, image.size()) == image.size());
    CHECK(ota_app_valid() && erases == 1);
    CHECK(flash.at(OTA_APP_START - flash_base + image.size()) == 0xff);
    CHECK(flash.at(OTA_SLOT_START - flash_base - 1) == 0x51 && flash.at(OTA_SLOT_END - flash_base) == 0x51);
    const auto before = writes;
    CHECK(request(begin, 0, h) == image.size());
    CHECK(request(data, 768, raw.subspan(768)) == image.size());
    ota_reset();
    CHECK(request(finish, image.size()) == image.size());
    CHECK(request(begin, 0, h) == image.size());
    CHECK(request(run) == image.size() && ran && writes == before);
    // Reject a different package with invalid vectors before touching the current app.
    auto other = image;
    set_word(other, 4, 0x08000101);
    CHECK(request(begin, 0, header(other)) == 0);
    CHECK(request(data, 0, View(other).first(256), OTA_BAD_IMAGE) == 0);
    CHECK(ota_app_valid() && erases == 1);
    flash[OTA_APP_START - flash_base + 100] ^= 1;
    CHECK(!ota_app_valid());
}

static void check_interrupted()
{
    const auto image = make_image();
    const auto h = header(image);
    for (bool after_all_data : {false, true}) {
        setup();
        request(begin, 0, h);
        if (after_all_data) transmit(image);
        else request(data, 0, View(image).first(256));
        ota_reset();
        CHECK(!ota_app_valid());
        CHECK(request(finish, image.size(), {}, OTA_NO_SESSION) == 0);
        CHECK(request(begin, 0, h) == 0);
        transmit(image);
        CHECK(request(finish, image.size()) == image.size() && ota_app_valid());
    }
    for (int failure : {0, 1, 2}) {
        setup();
        request(begin, 0, h);
        fail_erase = !failure;
        fail_write = failure;
        CHECK(request(data, 0, View(image).first(256), OTA_FLASH_ERROR) == 0);
        CHECK(!ota_app_valid());
        fail_erase = false;
        CHECK(request(begin, 0, h) == 0);
        transmit(image);
        fail_write = writes + 1;
        CHECK(request(finish, image.size(), {}, OTA_FLASH_ERROR) == 0);
        CHECK(!ota_app_valid());
    }
    for (bool wrong_tag : {false, true}) {
        setup();
        auto changed = image;
        changed.at(wrong_tag ? OTA_TAG_OFFSET : 100) ^= 1;
        request(begin, 0, wrong_tag ? header(changed) : h);
        transmit(changed);
        CHECK(request(finish, changed.size(), {}, OTA_BAD_IMAGE) == 0);
        CHECK(!ota_app_valid() && request(begin, 0, h) == 0);
    }
}

int main(int argc, char **argv)
{
    if (argc == 2 && !std::strcmp(argv[1], "--stdio")) {
        setup();
        stdio_mode = true;
#ifdef _WIN32
        _setmode(_fileno(stdin), _O_BINARY);
        _setmode(_fileno(stdout), _O_BINARY);
#endif
        int c;
        while (!ran && (c = std::getchar()) != EOF) ota_rx(static_cast<uint8_t>(c));
        return ran ? 0 : 1;
    }
    check_parser();
    check_headers_and_vectors();
    check_slot_boundaries();
    check_transfer();
    check_interrupted();
}
