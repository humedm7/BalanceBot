#pragma once

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLESecurity.h>
#include <Preferences.h>
#include <esp_random.h>
#include <freertos/queue.h>

namespace balancebot {

class BluetoothLink {
    static constexpr char kService[] = "22840160-0416-48b9-8d20-9b16786ac219";
    static constexpr char kTelemetry[] = "22840161-0416-48b9-8d20-9b16786ac219";
    static constexpr char kCommand[] = "22840162-0416-48b9-8d20-9b16786ac219";
    static constexpr char kResponse[] = "22840163-0416-48b9-8d20-9b16786ac219";

public:
    struct Request {
        char message[80];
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

        void onWrite(BLECharacteristic *characteristic) override {
            const size_t length = characteristic->getLength();
            Request request{};
            if (!length || length >= sizeof(request.message)) return;
            memcpy(request.message, characteristic->getData(), length);
            xQueueSend(queue, &request, 0);
        }
    } receiver;

    BLEServer *server = nullptr;
    BLECharacteristic *telemetry = nullptr;
    BLECharacteristic *response = nullptr;
    uint32_t pin = 0;
    uint32_t lastTelemetry = 0;

public:
    void begin() {
        Preferences settings;
        if (!settings.begin("balancebot", false)) return;
        pin = settings.getUInt("ble-pin", 0);
        if (!pin) {
            pin = 100000 + esp_random() % 900000;
            if (settings.putUInt("ble-pin", pin) != sizeof(pin)) pin = 0;
        }
        settings.end();
        if (!pin) return;
        receiver.queue = xQueueCreate(4, sizeof(Request));
        if (!receiver.queue) return;
        BLEDevice::init("BalanceBot MINI P5");
        if (!BLEDevice::getInitialized()) return;

        BLESecurity::setPassKey(true, pin);
        BLESecurity::setCapability(ESP_IO_CAP_OUT);
        BLESecurity::setAuthenticationMode(true, true, true);
        server = BLEDevice::createServer();
        server->advertiseOnDisconnect(true);
        auto *service = server->createService(kService);
        telemetry = service->createCharacteristic(kTelemetry, BLECharacteristic::PROPERTY_READ);
        telemetry->setAccessPermissions(ESP_GATT_PERM_READ_ENC_MITM);
        response = service->createCharacteristic(kResponse, BLECharacteristic::PROPERTY_READ);
        response->setAccessPermissions(ESP_GATT_PERM_READ_ENC_MITM);
        auto *command = service->createCharacteristic(kCommand, BLECharacteristic::PROPERTY_WRITE);
        command->setAccessPermissions(ESP_GATT_PERM_WRITE_ENC_MITM);
        command->setCallbacks(&receiver);
        service->start();
        auto *advertising = BLEDevice::getAdvertising();
        advertising->addServiceUUID(kService);
        advertising->setScanResponse(true);
        BLEDevice::startAdvertising();
    }

    void printPin(Print &out) const {
        if (server) out.printf("E BLE PIN %06lu\n", static_cast<unsigned long>(pin));
        else out.println("E BLE unavailable");
    }

    bool receive(Request &request) {
        return server && xQueueReceive(receiver.queue, &request, 0) == pdTRUE;
    }

    void reply(const Response &message) {
        message.publish(*response);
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
