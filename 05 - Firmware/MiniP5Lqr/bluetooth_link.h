#pragma once

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLE2902.h>
#include <freertos/queue.h>

namespace balancebot {

class BluetoothLink {
    static constexpr char kService[] = "22840160-0416-48b9-8d20-9b16786ac219";
    static constexpr char kTelemetry[] = "22840161-0416-48b9-8d20-9b16786ac219";
    static constexpr char kCommand[] = "22840162-0416-48b9-8d20-9b16786ac219";
    static constexpr char kFile[] = "22840164-0416-48b9-8d20-9b16786ac219";
    static constexpr char kResponse[] = "22840163-0416-48b9-8d20-9b16786ac219";

public:
    struct Request {
        char message[80];
        uint16_t peer = 0;
    };

    class Response : public Print {
        uint8_t bytes[512];
        size_t size = 0;

    public:
        using Print::write;

        size_t write(uint8_t byte) override {
            if (size == sizeof(bytes)) return 0;
            bytes[size++] = byte;
            return 1;
        }

        void publish(BLECharacteristic &characteristic) const {
            characteristic.setValue(bytes, size);
        }
    };

private:
    class Receiver : public BLECharacteristicCallbacks {
    public:
        QueueHandle_t queue = nullptr;

#ifdef CONFIG_NIMBLE_ENABLED
        void onWrite(BLECharacteristic *characteristic, ble_gap_conn_desc *peer) override {
#else
        void onWrite(BLECharacteristic *characteristic, esp_ble_gatts_cb_param_t *peer) override {
#endif
            const size_t length = characteristic->getLength();
            Request request{};
            if (!length || length >= sizeof(request.message)) return;
            memcpy(request.message, characteristic->getData(), length);
#ifdef CONFIG_NIMBLE_ENABLED
            request.peer = peer->conn_handle;
#else
            request.peer = peer->write.conn_id;
#endif
            xQueueSend(queue, &request, 0);
        }
    } receiver;

    BLEServer *server = nullptr;
    BLECharacteristic *telemetry = nullptr;
    BLECharacteristic *response = nullptr;
    BLECharacteristic *fileData = nullptr;
    static constexpr size_t kWindow = 2048;
    uint8_t window[kWindow];
    size_t sent = 0, windowSize = 0;
    uint32_t baseOffset = 0, fileToken = 0, fileDeadline = 0;
    uint16_t filePeer = 0;
    uint32_t lastTelemetry = 0;

public:
    void begin() {
        receiver.queue = xQueueCreate(4, sizeof(Request));
        if (!receiver.queue) return;
        BLEDevice::init("BalanceBot");
        if (!BLEDevice::getInitialized()) return;

#ifdef CONFIG_NIMBLE_ENABLED
        // This firmware adds a characteristic. Use a stable alternate identity
        // so older Core Bluetooth caches discover the revised GATT table.
        uint8_t address[6];
        if (ble_hs_id_copy_addr(BLE_ADDR_PUBLIC, address, nullptr) == 0) {
            address[3] ^= 0xb2;
            address[5] |= 0xc0; // Bluetooth static random address.
            if (BLEDevice::setOwnAddr(address)) BLEDevice::setOwnAddrType(BLE_OWN_ADDR_RANDOM);
        }
#endif
        BLEDevice::setMTU(247);
        server = BLEDevice::createServer();
        server->advertiseOnDisconnect(true);
        auto *service = server->createService(kService);
        telemetry = service->createCharacteristic(kTelemetry, BLECharacteristic::PROPERTY_READ);
        telemetry->setAccessPermissions(ESP_GATT_PERM_READ);
        response = service->createCharacteristic(kResponse, BLECharacteristic::PROPERTY_READ);
        response->setAccessPermissions(ESP_GATT_PERM_READ);
        auto *command = service->createCharacteristic(kCommand, BLECharacteristic::PROPERTY_WRITE);
        command->setAccessPermissions(ESP_GATT_PERM_WRITE);
        command->setCallbacks(&receiver);
        fileData = service->createCharacteristic(kFile, BLECharacteristic::PROPERTY_NOTIFY);
#ifndef CONFIG_NIMBLE_ENABLED
        fileData->addDescriptor(new BLE2902());
#endif
        service->start();
        auto *advertising = BLEDevice::getAdvertising();
        advertising->addServiceUUID(kService);
        advertising->setScanResponse(true);
        BLEDevice::startAdvertising();
    }

    bool receive(Request &request) {
        return server && xQueueReceive(receiver.queue, &request, 0) == pdTRUE;
    }

    void reply(const Response &message) {
        message.publish(*response);
    }

    template<class ReadBlock>
    void startFile(uint16_t peer, uint32_t token, uint32_t offset, ReadBlock readBlock) {
        sent = 0;
        windowSize = readBlock(window, sizeof(window));
        baseOffset = offset;
        fileToken = token;
        filePeer = peer;
        fileDeadline = millis() + 350;
    }

    void pumpFile() {
        if (sent >= windowSize) return;
        if (int32_t(millis() - fileDeadline) >= 0 || !server->getConnectedCount()) {
            sent = windowSize;
            return;
        }
        const int payload = int(server->getPeerMTU(filePeer)) - 3 - 8;
        if (payload <= 0) return;
        uint8_t frame[244];
        const size_t count = min(min(size_t(payload), sizeof(frame) - 8), windowSize - sent);
        const uint32_t offset = baseOffset + sent;
        memcpy(frame, &fileToken, 4);
        memcpy(frame+4, &offset, 4);
        memcpy(frame+8, window+sent, count);
#ifdef CONFIG_NIMBLE_ENABLED
        auto *packet = ble_hs_mbuf_from_flat(frame, count+8);
        if (packet && ble_gatts_notify_custom(filePeer, fileData->getHandle(), packet) == 0) sent += count;
#else
        if (esp_ble_gatts_send_indicate(server->getGattsIf(), filePeer, fileData->getHandle(),
                count+8, frame, false) == ESP_OK) sent += count;
#endif
    }

    bool telemetryDue() {
        const uint32_t now = millis();
        if (!server || !server->getConnectedCount() || now - lastTelemetry < 100) return false;
        lastTelemetry = now;
        return true;
    }

    void publishTelemetry(const char *message, size_t size) {
        telemetry->setValue(reinterpret_cast<const uint8_t *>(message), size);
    }
};

}
