#pragma once

#include <Arduino.h>
#include <LittleFS.h>
#include <esp_crc.h>
#include <esp_heap_caps.h>
#include <esp_partition.h>
#include <esp_random.h>
#include <mbedtls/sha256.h>
#include "control.h"
#include "fram_journal.h"

namespace balancebot {

struct RunSample {
    uint64_t elapsedUs;
    Vec accel, gyro;
    float pitch, rate, target, speed, position;
    int32_t netSteps[2];
    uint16_t gyroAge, accelAge, gap;
    int16_t imuTemp, chipTemp;
    uint8_t direction[2];
    int8_t requestedSteps[2];
    int16_t requestedForward, requestedTurn;  // Signed thousandths of joystick range.
    uint8_t reserved[2];
};
static_assert(sizeof(RunSample) == 80, "Update the USB decoder when changing the log format");

struct RunHeader {
    char magic[8] = "BBRUN02";
    uint64_t durationUs = 0, frames = 0;
    uint32_t count = 0, sampleBytes = sizeof(RunSample);
    char config[32]{}, reason[80]{};
    uint64_t identifier = 0, reserved = 0;
};
static_assert(sizeof(RunHeader) == 160, "Update the USB decoder when changing the log format");

// The caller holds the same mode/storage mutex for all buffer and filesystem access.
class RunLog {
    static constexpr uint64_t kRetentionUs = 30000000;
    static constexpr size_t kFullRateCapacity = kRetentionUs / kControlPeriodUs;
    static constexpr uint64_t kFallbackPeriodUs = 40000;
    static constexpr size_t kFlashReserve = 256 * 1024;
    RunSample *samples = nullptr;
    size_t capacity = 0;
    RunHeader header;
    FramJournal<RunSample> fram;
    bool mounted = false;
    char proofId[17]{};
    uint8_t proofHash[32]{};
    File proofFile;
    mbedtls_sha256_context proofContext;
    bool proofReady = false;
    bool framRetry = false;
    uint64_t samplePeriodUs = kControlPeriodUs;
    uint64_t nextSampleUs = 0;

    bool partitionBlank() {
        const auto *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                                   ESP_PARTITION_SUBTYPE_DATA_SPIFFS, "spiffs");
        if (!part) return false;
        uint32_t page[256];
        for (size_t offset = 0; offset < part->size; offset += sizeof(page)) {
            if (esp_partition_read(part, offset, page, sizeof(page)) != ESP_OK) return false;
            for (uint32_t word : page) {
                if (word != UINT32_MAX) return false;
            }
            if (offset % 65536 == 0) delay(1);
        }
        return true;
    }

    bool validId(const char *id) {
        return strlen(id) == 16 && strspn(id, "0123456789abcdef") == 16;
    }

    bool footer(File &file, uint32_t &crc) {
        return file && file.size() >= sizeof(RunHeader) + sizeof(crc) &&
               file.seek(file.size() - sizeof(crc)) && file.read(reinterpret_cast<uint8_t *>(&crc), sizeof(crc)) == sizeof(crc);
    }

    bool commitStaged(char (&path)[24], uint64_t identifier) {
        if (!identifier) identifier = newIdentifier();
        snprintf(path, sizeof(path), "/%016llx.bbr", static_cast<unsigned long long>(identifier));
        return !LittleFS.exists(path) && LittleFS.rename("/pending.tmp", path);
    }

    static uint64_t newIdentifier() {
        return (uint64_t(esp_random()) << 32 | esp_random()) | 1;
    }

    void recoverStaged() {
        File file = LittleFS.open("/pending.tmp", FILE_READ);
        if (!file) return;
        uint32_t expectedCrc, crc = 0;
        RunHeader staged{};
        if (footer(file, expectedCrc) && file.seek(0) &&
                file.read(reinterpret_cast<uint8_t *>(&staged), sizeof(staged)) == sizeof(staged) &&
                (!memcmp(staged.magic, "BBRUN01", 8) || !memcmp(staged.magic, "BBRUN02", 8)) &&
                staged.sampleBytes == sizeof(RunSample) &&
                staged.count && staged.count <= staged.frames &&
                file.size() == sizeof(staged) + uint64_t(staged.count) * sizeof(RunSample) + sizeof(expectedCrc) &&
                file.seek(0)) {
            size_t remaining = file.size() - sizeof(expectedCrc);
            uint8_t block[512];
            while (remaining) {
                const size_t count = min(remaining, sizeof(block));
                if (file.read(block, count) != count) break;
                crc = esp_crc32_le(crc, block, count);
                remaining -= count;
            }
            file.close();
            char path[24];
            const auto identifier = staged.magic[6] == '2' ? staged.identifier : 0;
            if (!remaining && crc == expectedCrc && commitStaged(path, identifier)) return;
        }
        file.close();
        LittleFS.remove("/pending.tmp");
    }

    void prepareMountedStorage() {
        recoverStaged();
        capacity = kFullRateCapacity;
        samples = static_cast<RunSample *>(heap_caps_malloc(capacity * sizeof(RunSample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!samples) {
            samplePeriodUs = kFallbackPeriodUs;
            capacity = kRetentionUs / samplePeriodUs;
            samples = static_cast<RunSample *>(heap_caps_malloc(capacity * sizeof(RunSample), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        }
    }

    void recoverJournal() {
        const auto identifier = fram.id();
        if (!identifier) return;
        framRetry = true;
        if (!mounted || !samples) return;
        char path[24];
        snprintf(path, sizeof(path), "/%016llx.bbr", static_cast<unsigned long long>(identifier));
        if (LittleFS.exists(path)) {
            fram.clear(identifier);
            framRetry = false;
            return;
        }
        header = {};
        header.identifier = identifier;
        snprintf(header.config, sizeof(header.config), "%s", fram.configuration());
        snprintf(header.reason, sizeof(header.reason), "RESET recovered from FRAM");
        const uint32_t end = fram.frames();
        for (uint32_t frame = end - min<uint32_t>(end, capacity); frame < end; ++frame) {
            if (frame % 64 == 0) delay(1);
            RunSample row;
            if (fram.sample(frame, row)) samples[header.frames++ % capacity] = row;
        }
        if (!header.frames) return;
        const uint64_t last = samples[header.frames - 1].elapsedUs;
        finish(last, "RESET recovered from FRAM");
        save();
    }

public:
    bool pending = false;

    void setup(const char *config) {
        mounted = LittleFS.begin(false);
        if (!mounted && partitionBlank() && LittleFS.format()) mounted = LittleFS.begin(false);
        if (mounted) prepareMountedStorage();
        fram.begin(config);
        recoverJournal();
    }

    void serviceJournal() { fram.drain(); }

    void start(const char *config) {
        header = {};
        header.identifier = newIdentifier();
        nextSampleUs = 0;
        snprintf(header.config, sizeof(header.config), "%s", config);
    }

    uint64_t identifier() const { return header.identifier; }

    void append(const RunSample &row) {
        if (!samples || row.elapsedUs < nextSampleUs) return;
        samples[header.frames++ % capacity] = row;
        fram.enqueue(header.identifier, row);
        // Use a fixed time grid for the lower-rate internal RAM fallback.
        if (samplePeriodUs != kControlPeriodUs) {
            nextSampleUs = row.elapsedUs - row.elapsedUs % samplePeriodUs + samplePeriodUs;
        }
    }

    void finish(uint64_t duration, const char *reason) {
        header.durationUs = duration;
        header.count = min<uint64_t>(header.frames, capacity);
        while (header.count && duration > samples[(header.frames - header.count) % capacity].elapsedUs + kRetentionUs) {
            --header.count;
        }
        snprintf(header.reason, sizeof(header.reason), "%s", reason);
        pending = header.count != 0;
    }

    void save() {
        pending = false;
        fram.drain();
        if (fram.id() == header.identifier) framRetry = true;
        const size_t bytes = header.count * sizeof(RunSample);
        if (LittleFS.totalBytes() < LittleFS.usedBytes() + bytes + kFlashReserve) {
            Serial.println("E LOG storage full; run could not be saved");
            return;
        }
        File file = LittleFS.open("/pending.tmp", FILE_WRITE);
        uint32_t crc = 0;
        auto write = [&](const void *data, size_t length) {
            const auto *p = static_cast<const uint8_t *>(data);
            // Stage PSRAM data in internal RAM before programming flash.
            uint8_t block[512];
            while (length) {
                const size_t count = min(length, sizeof(block));
                memcpy(block, p, count);
                crc = esp_crc32_le(crc, block, count);
                if (file.write(block, count) != count) return false;
                length -= count;
                p += count;
            }
            return true;
        };
        const size_t first = (header.frames - header.count) % capacity;
        const size_t tail = min<size_t>(header.count, capacity - first);
        const bool complete = file && write(&header, sizeof(header)) &&
            write(samples + first, tail * sizeof(RunSample)) &&
            write(samples, bytes - tail * sizeof(RunSample)) &&
            file.write(reinterpret_cast<const uint8_t *>(&crc), sizeof(crc)) == sizeof(crc);
        file.close();
        char path[24];
        if (complete && commitStaged(path, header.identifier)) {
            if (fram.id() == header.identifier) {
                fram.clear(header.identifier);
                framRetry = false;
            }
            Serial.printf("E LOG saved %s\n", path + 1);
        } else {
            LittleFS.remove("/pending.tmp");
            Serial.println("E LOG save failed");
        }
    }

    size_t readBlock(const char *id, uint32_t offset, uint8_t *data, size_t size) {
        if (!mounted || !validId(id)) return 0;
        char path[24];
        snprintf(path, sizeof(path), "/%s.bbr", id);
        File file = LittleFS.open(path, FILE_READ);
        if (!file || offset >= file.size() || !file.seek(offset)) return 0;
        return file.read(data, size);
    }

    void serviceProof() {
        if (!proofFile) return;
        uint8_t bytes[2048];
        const size_t count = proofFile.read(bytes, sizeof(bytes));
        if (count) mbedtls_sha256_update(&proofContext, bytes, count);
        if (!count || proofFile.position() == proofFile.size()) {
            proofReady = proofFile.position() == proofFile.size() &&
                         mbedtls_sha256_finish(&proofContext, proofHash) == 0;
            proofFile.close();
            mbedtls_sha256_free(&proofContext);
        }
    }

    void proof(const char *id, Print &out) {
        if (!mounted || !validId(id)) { out.println("E LOG error"); return; }
        if (!strcmp(proofId, id)) {
            if (proofReady) {
                out.printf("E LOG proof %s ", id);
                for (uint8_t byte : proofHash) out.printf("%02x", unsigned(byte));
                out.println();
                return;
            }
            if (proofFile) { out.println("E LOG hashing"); return; }
        }
        if (proofFile) {
            proofFile.close();
            mbedtls_sha256_free(&proofContext);
        }
        char path[24];
        snprintf(path, sizeof(path), "/%s.bbr", id);
        proofReady = false;
        proofFile = LittleFS.open(path, FILE_READ);
        if (!proofFile) { out.println("E LOG error"); return; }
        memcpy(proofId, id, sizeof(proofId));
        mbedtls_sha256_init(&proofContext);
        mbedtls_sha256_starts(&proofContext, 0);
        out.println("E LOG hashing");
    }

    void listQueue(unsigned long start, Print &out) {
        struct Entry { char id[17]; unsigned size; uint32_t crc; } page[8]{};
        size_t count = 0;
        unsigned long index = 0;
        bool more = false;
        File root = LittleFS.open("/");
        for (File file = root.openNextFile(); file; file = root.openNextFile()) {
            const String name = file.name();
            const String id = name.substring(0, 16);
            if (name.length() != 20 || !name.endsWith(".bbr") || !validId(id.c_str())) continue;
            if (index++ < start) continue;
            uint32_t crc;
            if (!footer(file, crc)) continue;
            if (count == sizeof(page) / sizeof(page[0])) { more = true; break; }
            memcpy(page[count].id, id.c_str(), sizeof(page[count].id));
            page[count].size = unsigned(file.size());
            page[count++].crc = crc;
        }
        out.print("E LOG queue ");
        if (more) out.print(index - 1);
        else out.print("end");
        for (size_t i = 0; i < count; ++i) {
            out.printf(" %s:%u:%08lx", page[i].id, page[i].size, static_cast<unsigned long>(page[i].crc));
        }
        out.println();
    }

    void command(const char *line, Print &out, size_t blockLimit = 512) {
        if (!strcmp(line, "log init new install")) {
            if (mounted) {
                out.println("E LOG already initialized");
            } else if (LittleFS.format() && LittleFS.begin(false)) {
                mounted = true;
                prepareMountedStorage();
                out.println("E LOG initialized");
            } else {
                out.println("E LOG initialization failed");
            }
            return;
        }
        if (!strcmp(line, "log status")) {
            out.printf("E LOG status %s %u\n", mounted ? "mounted" : "unavailable", samples ? unsigned(capacity) : 0);
            return;
        }
        if (!strcmp(line, "log fram")) {
            out.printf("E LOG fram %s\n", fram.available() ? "ready" : "absent");
            return;
        }
        if (!mounted) {
            out.println("E LOG unavailable");
            return;
        }
        if (!strcmp(line, "log next")) {
            File root = LittleFS.open("/");
            for (File file = root.openNextFile(); file; file = root.openNextFile()) {
                const String name = file.name();
                const String id = name.substring(0, 16);
                uint32_t crc;
                if (name.endsWith(".bbr") && validId(id.c_str()) && footer(file, crc)) {
                    out.printf("E LOG next %s %u %08lx\n", id.c_str(), unsigned(file.size()), (unsigned long)crc);
                    return;
                }
            }
            out.println("E LOG empty");
            return;
        }
        unsigned long start;
        if (sscanf(line, "log queue %lu", &start) == 1) {
            listQueue(start, out);
            return;
        }
        char id[17]{};
        unsigned long value;
        const bool read = sscanf(line, "log read %16s %lu", id, &value) == 2;
        const bool ack = !read && sscanf(line, "log ack %16s %lx", id, &value) == 2;
        if ((read || ack) && validId(id)) {
            char path[24];
            snprintf(path, sizeof(path), "/%s.bbr", id);
            File file = LittleFS.open(path, FILE_READ);
            if (read && file && value < file.size() && file.seek(value)) {
                uint8_t bytes[512];
                char hex[sizeof(bytes) * 2 + 1];
                const size_t count = file.read(bytes, min(blockLimit, sizeof(bytes)));
                static const char digits[] = "0123456789abcdef";
                for (size_t i = 0; i < count; ++i) {
                    hex[2*i] = digits[bytes[i] >> 4];
                    hex[2*i + 1] = digits[bytes[i] & 15];
                }
                hex[2*count] = 0;
                if (count) {
                    out.printf("E LOG data %s %lu %s\n", id, value, hex);
                    return;
                }
            }
            uint32_t crc;
            if (ack && footer(file, crc) && crc == value) {
                file.close();
                if (LittleFS.remove(path)) {
                    out.printf("E LOG cleared %s\n", id);
                    if (framRetry) recoverJournal();
                    return;
                }
            }
        }
        out.println("E LOG error");
    }
};
}
