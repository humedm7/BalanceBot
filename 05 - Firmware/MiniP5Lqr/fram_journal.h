#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <esp_crc.h>
#include <cstring>

namespace balancebot {

// Optional 3.3 V CY15B104Q on the Nano's exposed SPI header. The controller
// only queues samples. Arduino's loop owns the SPI peripheral and journal.
template<class Sample>
class FramJournal {
    static constexpr size_t kSlots = 6001; // One spare slot protects the oldest committed sample.
    static constexpr uint32_t kMagic = 0x42424632;
    static constexpr size_t kData = 128;
    struct State {
        uint64_t id;
        uint32_t magic, frames;
        char config[32];
        uint32_t crc;
    };
    struct Record { uint64_t id; Sample sample; };
    static_assert(sizeof(State) <= 64);
    static_assert(kData + kSlots * (sizeof(Sample) + sizeof(uint32_t)) <= 512 * 1024);

    QueueHandle_t queue = nullptr;
    State state{};
    char config[32]{};
    bool active = false;

    static void select() { SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0)); digitalWrite(SS, LOW); }
    static void deselect() { digitalWrite(SS, HIGH); SPI.endTransaction(); }
    static void address(uint32_t offset) {
        SPI.transfer(uint8_t(offset >> 16));
        SPI.transfer(uint8_t(offset >> 8));
        SPI.transfer(uint8_t(offset));
    }
    static void read(uint32_t offset, void *data, size_t length) {
        select();
        SPI.transfer(0x03);
        address(offset);
        auto *bytes = static_cast<uint8_t *>(data);
        while (length--) *bytes++ = SPI.transfer(0);
        deselect();
    }
    static void write(uint32_t offset, const void *data, size_t length) {
        select();
        SPI.transfer(0x06);
        deselect();
        select();
        SPI.transfer(0x02);
        address(offset);
        auto *bytes = static_cast<const uint8_t *>(data);
        while (length--) SPI.transfer(*bytes++);
        deselect();
    }
    static uint32_t checksum(const State &s) {
        return esp_crc32_le(0, reinterpret_cast<const uint8_t *>(&s), offsetof(State, crc));
    }
    static bool valid(const State &s) { return s.id && s.magic == kMagic && s.frames && s.crc == checksum(s); }
    static size_t slot(uint32_t frame) { return kData + (frame % kSlots) * (sizeof(Sample) + sizeof(uint32_t)); }
    static uint32_t sampleCrc(uint64_t id, uint32_t frame, const Sample &sample) {
        uint32_t crc = esp_crc32_le(0, reinterpret_cast<const uint8_t *>(&id), sizeof(id));
        crc = esp_crc32_le(crc, reinterpret_cast<const uint8_t *>(&frame), sizeof(frame));
        return esp_crc32_le(crc, reinterpret_cast<const uint8_t *>(&sample), sizeof(sample));
    }

public:
    void begin(const char *configId) {
        snprintf(config, sizeof(config), "%s", configId);
        pinMode(SS, OUTPUT);
        digitalWrite(SS, HIGH);
        SPI.begin(SCK, MISO, MOSI, SS);
        const uint8_t expected[] = {0x7f,0x7f,0x7f,0x7f,0x7f,0x7f,0xc2,0x26};
        select();
        SPI.transfer(0x9f);
        bool match = true;
        for (auto byte : expected) if (SPI.transfer(0) != byte) match = false;
        deselect();
        if (!match) { SPI.end(); return; }
        queue = xQueueCreate(32, sizeof(Record));
        active = queue != nullptr;
        if (!active) return;
        State a{}, b{};
        read(0, &a, sizeof(a));
        read(64, &b, sizeof(b));
        if (valid(a)) state = a;
        if (valid(b) && (!state.id || b.frames > state.frames)) state = b;
    }

    void enqueue(uint64_t id, const Sample &sample) {
        if (queue) {
            const Record record{id, sample};
            xQueueSend(queue, &record, 0);
        }
    }

    void drain() {
        if (!queue) return;
        Record record;
        for (int i=0; i<8 && xQueueReceive(queue, &record, 0)==pdTRUE; ++i) {
            if (state.id && state.id != record.id) continue; // Preserve an older unsynced recovery.
            if (!state.id) {
                state = {};
                state.id = record.id;
                state.magic = kMagic;
                memcpy(state.config, config, sizeof(config));
            }
            const auto offset = slot(state.frames);
            const auto crc = sampleCrc(state.id, state.frames, record.sample);
            write(offset, &record.sample, sizeof(record.sample));
            write(offset + sizeof(record.sample), &crc, sizeof(crc));
            ++state.frames;
            state.crc = checksum(state);
            write((state.frames & 1) ? 64 : 0, &state, sizeof(state));
        }
    }

    bool available() const { return active; }
    uint64_t id() const { return state.id; }
    uint32_t frames() const { return state.frames; }
    const char *configuration() const { return state.config; }

    bool sample(uint32_t frame, Sample &value) {
        if (frame >= state.frames || state.frames - frame >= kSlots) return false;
        const auto offset = slot(frame);
        uint32_t crc;
        read(offset, &value, sizeof(value));
        read(offset + sizeof(value), &crc, sizeof(crc));
        return crc == sampleCrc(state.id, frame, value);
    }

    void clear(uint64_t id) {
        if (!queue || state.id != id) return;
        xQueueReset(queue);
        const uint64_t zero = 0;
        // Invalidate the older header first so interruption can only leave
        // the latest snapshot or a cleared journal.
        const uint32_t current = (state.frames & 1) ? 64 : 0;
        write(64 - current, &zero, sizeof(zero));
        write(current, &zero, sizeof(zero));
        state = {};
    }
};
}
