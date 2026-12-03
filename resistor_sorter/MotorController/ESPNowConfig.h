#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

constexpr uint8_t WIFI_CHANNEL = 1;
constexpr int NUM_BINS = 6;

struct SortCommand {
  uint32_t seq;
  int32_t bin;
};

enum SortState : int32_t {
  SORT_STARTED = 1,
  SORT_DONE = 2,
  SORT_BUSY = 3,
  SORT_INVALID = 4,
  SORT_NOT_READY = 5,
};

struct SortStatus {
  uint32_t seq;
  int32_t bin;
  int32_t state;
};

static_assert(sizeof(SortCommand) == 8, "Unexpected packet size");
static_assert(sizeof(SortStatus) == 12, "Unexpected packet size");

inline bool CheckESP(esp_err_t result, const char* action) {
  if (result == ESP_OK) return true;
  Serial.printf("%s failed: %s\n", action, esp_err_to_name(result));
  return false;
}

inline bool ESPNowInit(const uint8_t* peerMAC) {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  Serial.print("Local MAC: ");
  Serial.println(WiFi.macAddress());
  if (!CheckESP(esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE), "Set channel")) return false;
  if (!CheckESP(esp_now_init(), "ESP-NOW init")) return false;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, peerMAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (!CheckESP(esp_now_add_peer(&peer), "Add peer")) return false;
  Serial.println("ESP-NOW initialized");
  return true;
}
