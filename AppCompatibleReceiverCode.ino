#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>  // For persistent storage

#include <Wire.h>
#include <Adafruit_ADS1X15.h>

#include "esp_gap_ble_api.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"

#define SERVICE_UUID        "abcd1234-1111-2222-3333-abcdef123456"
#define RX_CHAR_UUID        "abcd1234-1111-2222-3333-abcdef654321"
#define BATTERY_NOTIFY_UUID "abcd1234-1111-2222-3333-abcdef999999"

#define USE_REAL_ADS1015     0
#define USE_REAL_DAC         1

#define RESET_BUTTON_PIN     0
#define IDLE_TIMEOUT_MS      120000

Adafruit_ADS1015 ads;
float scaleFactor = 30.0 / 3.3;

typedef struct Message {
  int potValue;
} Message;

typedef struct BatteryPacket {
  int soc;
} BatteryPacket;

Message incomingData;
BatteryPacket batteryTx;

BLECharacteristic* batteryChar;
BLECharacteristic* rxChar;
BLEServer* pServer;

bool deviceConnected = false;
bool oldDeviceConnected = false;
unsigned long lastActivityTime = 0;
bool pairingLocked = false;
String lockedDeviceAddress = "";
uint16_t currentConnId = 0;

Preferences preferences;  // For persistent storage

static void my_gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* param) {
  if (event == ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT) {
    Serial.printf("Connection params updated: status=%d\n", param->update_conn_params.status);
  }
}

/* ---------------- PERSISTENT STORAGE FUNCTIONS ---------------- */
void savePairingLock(String address) {
  preferences.begin("ble-lock", false);
  preferences.putString("locked-addr", address);
  preferences.putBool("is-locked", true);
  preferences.putULong("lock-time", millis());
  preferences.end();
  Serial.println("💾 Pairing lock saved to flash");
}

void loadPairingLock() {
  preferences.begin("ble-lock", true);
  pairingLocked = preferences.getBool("is-locked", false);
  lockedDeviceAddress = preferences.getString("locked-addr", "");
  unsigned long savedTime = preferences.getULong("lock-time", 0);
  preferences.end();
  
  if (pairingLocked) {
    // Calculate elapsed time since lock (accounting for reboot)
    lastActivityTime = millis();  // Reset to current time
    
    Serial.println("📂 Loaded pairing lock from flash");
    Serial.print("   Locked to: ");
    Serial.println(lockedDeviceAddress);
  } else {
    Serial.println("📂 No pairing lock found in flash");
  }
}

void clearPairingLock() {
  preferences.begin("ble-lock", false);
  preferences.clear();
  preferences.end();
  
  pairingLocked = false;
  lockedDeviceAddress = "";
  
  Serial.println("🗑️  Pairing lock cleared from flash");
}

/* ---------------- RX CALLBACK ---------------- */
class CharCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    
    lastActivityTime = millis();
    
    uint8_t* pData = pCharacteristic->getData();
    size_t length = pCharacteristic->getValue().length();
    
    Serial.printf("📦 Received packet: %d bytes\n", length);
    
    Serial.print("   Data (hex): ");
    for (size_t i = 0; i < length; i++) {
      Serial.printf("%02X ", pData[i]);
    }
    Serial.println();

    if (length == sizeof(Message)) {
      memcpy(&incomingData, pData, sizeof(Message));

      int receivedValue = constrain(incomingData.potValue, 0, 255);
      int dacValue = map(receivedValue, 0, 255, 75, 255);
      dacValue = constrain(dacValue, 75, 255);

      #if USE_REAL_DAC
        dacWrite(25, dacValue);
      #endif

      Serial.print("✅ Received pot: ");
      Serial.print(receivedValue);
      Serial.print(" → DAC: ");
      Serial.println(dacValue);
    } else if (length == 1) {
      int receivedValue = constrain(pData[0], 0, 255);
      int dacValue = map(receivedValue, 0, 255, 75, 255);
      dacValue = constrain(dacValue, 75, 255);

      #if USE_REAL_DAC
        dacWrite(25, dacValue);
      #endif

      Serial.print("✅ Received pot (1 byte): ");
      Serial.print(receivedValue);
      Serial.print(" → DAC: ");
      Serial.println(dacValue);
    } else {
      Serial.printf("⚠️ Unexpected size: got %d bytes\n", length);
    }
  }
};

/* ---------------- SERVER CALLBACK ---------------- */
class ServerCallback : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    
    Serial.println("\n📱 === CONNECTION EVENT ===");
    
    deviceConnected = true;
    currentConnId = pServer->getConnId();
    
    esp_ble_bond_dev_t* dev_list = NULL;
    int dev_num = esp_ble_get_bond_device_num();
    
    String currentDeviceAddr = "";
    
    if (dev_num > 0) {
      dev_list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
      if (dev_list != NULL) {
        esp_ble_get_bond_device_list(&dev_num, dev_list);
        
        if (dev_num > 0) {
          char addr_str[18];
          sprintf(addr_str, "%02X:%02X:%02X:%02X:%02X:%02X",
                  dev_list[dev_num-1].bd_addr[0], dev_list[dev_num-1].bd_addr[1],
                  dev_list[dev_num-1].bd_addr[2], dev_list[dev_num-1].bd_addr[3],
                  dev_list[dev_num-1].bd_addr[4], dev_list[dev_num-1].bd_addr[5]);
          currentDeviceAddr = String(addr_str);
          Serial.print("Device address: ");
          Serial.println(currentDeviceAddr);
        }
        free(dev_list);
      }
    }
    
    if (currentDeviceAddr == "") {
      currentDeviceAddr = "CONN_" + String(currentConnId);
      Serial.print("Using connection ID: ");
      Serial.println(currentDeviceAddr);
    }
    
    // Check if locked to different device
    if (pairingLocked && lockedDeviceAddress != "" && lockedDeviceAddress != currentDeviceAddr) {
      Serial.println("❌ REJECTED: Locked to another phone!");
      Serial.print("   Locked to: ");
      Serial.println(lockedDeviceAddress);
      Serial.print("   Attempted: ");
      Serial.println(currentDeviceAddr);
      Serial.println("   Press RESET button to unlock");
      
      pServer->disconnect(currentConnId);
      deviceConnected = false;
      return;
    }
    
    // Lock to this device and save to flash
    pairingLocked = true;
    lockedDeviceAddress = currentDeviceAddr;
    lastActivityTime = millis();
    
    savePairingLock(lockedDeviceAddress);  // 💾 Save to persistent storage
    
    Serial.println("✅ Connected & locked!");
    Serial.print("   Locked to: ");
    Serial.println(lockedDeviceAddress);
    
    esp_ble_conn_update_params_t params = {};
    params.min_int = 12;
    params.max_int = 24;
    params.latency = 0;
    params.timeout = 400;
    esp_ble_gap_update_conn_params(&params);
  }

  void onDisconnect(BLEServer* pServer) override {
    Serial.println("\n📱 === DISCONNECTION EVENT ===");
    
    oldDeviceConnected = deviceConnected;
    deviceConnected = false;
    lastActivityTime = millis();
    
    #if USE_REAL_DAC
      dacWrite(25, 0);
    #endif
    
    Serial.println("📱 Device disconnected");
    Serial.println("🔒 Device remains LOCKED");
    Serial.println("   Press RESET button to unlock");
    Serial.println("   (No auto-unlock on idle)");
  }
};

void checkResetButton() {
  if (digitalRead(RESET_BUTTON_PIN) == LOW) {
    delay(50);
    if (digitalRead(RESET_BUTTON_PIN) == LOW) {
      Serial.println("\n🔓 RESET PRESSED - Unlocking!");
      unlockPairing();
      
      while (digitalRead(RESET_BUTTON_PIN) == LOW) {
        delay(10);
      }
    }
  }
}

void unlockPairing() {
  clearPairingLock();  // 🗑️ Clear from persistent storage
  
  // Remove all bonded devices
  int dev_num = esp_ble_get_bond_device_num();
  Serial.printf("Removing %d bonded devices...\n", dev_num);
  
  if (dev_num > 0) {
    esp_ble_bond_dev_t* dev_list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
    esp_ble_get_bond_device_list(&dev_num, dev_list);
    
    for (int i = 0; i < dev_num; i++) {
      esp_ble_remove_bond_device(dev_list[i].bd_addr);
    }
    free(dev_list);
  }
  
  Serial.println("✅ Unlocked - Ready for new device!");
  
  #if USE_REAL_DAC
    dacWrite(25, 0);
  #endif
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n\n=====================================");
  Serial.println("🚀 ESP32 BLE with Persistent Lock");
  Serial.println("=====================================");

  pinMode(RESET_BUTTON_PIN, INPUT_PULLUP);
  Wire.begin();

  #if USE_REAL_ADS1015
    if (!ads.begin()) {
      Serial.println("⚠️  ADS1015 not found!");
    } else {
      ads.setGain(GAIN_ONE);
      Serial.println("✅ ADS1015 OK");
    }
  #else
    Serial.println("ℹ️  ADS1015 disabled (sim mode)");
  #endif

  // 📂 Load pairing lock from flash
  loadPairingLock();

  Serial.println("\n📡 Initializing BLE...");
  BLEDevice::init("ESP32_DEVKIT");
  
  esp_ble_gap_register_callback(my_gap_event_handler);

  Serial.println("🔧 Creating server...");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallback());

  Serial.println("🔧 Creating service...");
  BLEService* pService = pServer->createService(SERVICE_UUID);

  Serial.println("🔧 Creating RX (WRITE + WRITE_NR)...");
  rxChar = pService->createCharacteristic(
    RX_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  rxChar->setCallbacks(new CharCallback());

  Serial.println("🔧 Creating Battery (NOTIFY)...");
  batteryChar = pService->createCharacteristic(
    BATTERY_NOTIFY_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  batteryChar->addDescriptor(new BLE2902());

  Serial.println("▶️  Starting service...");
  pService->start();

  Serial.println("📡 Starting advertising...");
  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("\n=====================================");
  Serial.println("✅ BLE Ready!");
  
  if (pairingLocked) {
    Serial.println("🔒 LOCKED to: " + lockedDeviceAddress);
    Serial.println("   Only this device can connect");
    Serial.println("   Press RESET to unlock");
  } else {
    Serial.println("📱 Waiting for first device...");
  }
  
  Serial.println("=====================================\n");
}

void loop() {
  // Handle disconnection -> advertising restart
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    BLEDevice::startAdvertising();
    Serial.println("📡 Advertising restarted");
    oldDeviceConnected = deviceConnected;
  }
  
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  static unsigned long lastDebug = 0;
  if (millis() - lastDebug > 5000) {
    lastDebug = millis();
    Serial.print("Status: ");
    if (deviceConnected) {
      Serial.print("CONNECTED ✅ to ");
      Serial.println(lockedDeviceAddress);
    } else if (pairingLocked) {
      Serial.print("LOCKED 🔒 to ");
      Serial.println(lockedDeviceAddress);
      Serial.println("         Press RESET to unlock");
    } else {
      Serial.println("WAITING 📡");
    }
  }
  
  checkResetButton();
  
  if (deviceConnected) {
    float batteryVoltage;

    #if USE_REAL_ADS1015
      int16_t adcRaw = ads.readADC_SingleEnded(0);
      float dividerVoltage = adcRaw * (4.096 / 2047.0);
      batteryVoltage = (dividerVoltage * scaleFactor) - 0.40;
    #else
      static unsigned long lastChange = 0;
      static float fakeVoltage = 28.5;

      if (millis() - lastChange > 7000) {
        fakeVoltage = 22.0 + random(0, 840) / 100.0;
        lastChange = millis();
      }
      batteryVoltage = fakeVoltage;
    #endif

    int soc;
    if      (batteryVoltage >= 29.4) soc = 100;
    else if (batteryVoltage >= 29.0) soc = 98;
    else if (batteryVoltage >= 28.6) soc = 95;
    else if (batteryVoltage >= 28.2) soc = 90;
    else if (batteryVoltage >= 27.8) soc = 85;
    else if (batteryVoltage >= 27.4) soc = 80;
    else if (batteryVoltage >= 27.0) soc = 75;
    else if (batteryVoltage >= 26.6) soc = 70;
    else if (batteryVoltage >= 26.2) soc = 65;
    else if (batteryVoltage >= 25.8) soc = 60;
    else if (batteryVoltage >= 25.4) soc = 55;
    else if (batteryVoltage >= 25.0) soc = 50;
    else if (batteryVoltage >= 24.6) soc = 45;
    else if (batteryVoltage >= 24.2) soc = 40;
    else if (batteryVoltage >= 23.8) soc = 30;
    else if (batteryVoltage >= 23.4) soc = 20;
    else if (batteryVoltage >= 23.0) soc = 10;
    else if (batteryVoltage >= 22.6) soc = 5;
    else soc = 0;

    batteryTx.soc = soc;
    batteryChar->setValue((uint8_t*)&batteryTx, sizeof(batteryTx));
    batteryChar->notify();

    static int lastSoc = -1;
    if (soc != lastSoc) {
      Serial.print("🔋 SOC = ");
      Serial.print(soc);
      Serial.print(" %   (");
      Serial.print(batteryVoltage, 2);
      Serial.println(" V)");
      lastSoc = soc;
    }
  }

  delay(1000);
}