#include "engine_can.h"

#include "sensesp/ui/status_page_item.h"

#ifdef APRES_ENABLE_NMEA2000
#include <Arduino.h>
#include <N2kMessages.h>
#include <NMEA2000.h>
#include <cstring>
#include <driver/twai.h>

#include "sensesp/system/lambda_consumer.h"
#include "sensesp.h"
#endif

namespace {
sensesp::StatusPageItem<String>* can_status;

#ifdef APRES_ENABLE_NMEA2000
constexpr auto kCanTx = GPIO_NUM_5;
constexpr auto kCanRx = GPIO_NUM_6;
constexpr uint32_t kTrafficTimeoutMs = 5000;
constexpr unsigned long kTransmitPgns[] = {127488UL, 0};

class EngineCan : public tNMEA2000 {
 public:
  const char* status() const {
    twai_status_info_t info{};
    if (!controller_open_ || twai_get_status_info(&info) != ESP_OK) {
      return "Controller not running";
    }
    if (info.state == TWAI_STATE_BUS_OFF ||
        info.state == TWAI_STATE_RECOVERING) {
      return "CAN bus error, recovering";
    }
    if (received_frame_ && millis() - last_frame_ms_ < kTrafficTimeoutMs) {
      return "Receiving CAN traffic";
    }
    return "Controller started, no recent CAN traffic";
  }

  void poll() {
    twai_status_info_t info{};
    if (controller_open_ && twai_get_status_info(&info) == ESP_OK) {
      if (info.state == TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
      } else if (info.state == TWAI_STATE_STOPPED) {
        twai_start();
      }
    }
    ParseMessages();
  }

 protected:
  bool CANOpen() override {
    if (controller_open_) {
      return true;
    }
    twai_general_config_t config = TWAI_GENERAL_CONFIG_DEFAULT(kCanTx, kCanRx, TWAI_MODE_NORMAL);
    const twai_timing_config_t timing = TWAI_TIMING_CONFIG_250KBITS();
    const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&config, &timing, &filter) != ESP_OK) {
      return false;
    }
    if (twai_start() != ESP_OK) {
      twai_driver_uninstall();
      return false;
    }
    controller_open_ = true;
    return true;
  }

  bool CANSendFrame(unsigned long id, unsigned char len,
                    const unsigned char* data, bool) override {
    if (!controller_open_ || len > TWAI_FRAME_MAX_DLC) {
      return false;
    }
    twai_message_t frame{};
    frame.extd = 1;
    frame.ss = 1;
    frame.identifier = id;
    frame.data_length_code = len;
    memcpy(frame.data, data, len);
    return twai_transmit(&frame, 0) == ESP_OK;
  }

  bool CANGetFrame(unsigned long& id, unsigned char& len,
                   unsigned char* data) override {
    twai_message_t frame{};
    if (!controller_open_ || twai_receive(&frame, 0) != ESP_OK ||
        !frame.extd || frame.rtr || frame.data_length_code > TWAI_FRAME_MAX_DLC) {
      return false;
    }
    id = frame.identifier;
    len = frame.data_length_code;
    memcpy(data, frame.data, len);
    received_frame_ = true;
    last_frame_ms_ = millis();
    return true;
  }

 private:
  bool controller_open_ = false;
  bool received_frame_ = false;
  uint32_t last_frame_ms_ = 0;
};

EngineCan* engine_can;
#endif
}  // namespace

void setup_engine_can() {
  can_status = new sensesp::StatusPageItem<String>(
      "CAN board status", "Disabled in this firmware build", "NMEA 2000", 10);

#ifdef APRES_ENABLE_NMEA2000
  engine_can = new EngineCan();
  const uint64_t mac = ESP.getEfuseMac();
  const uint32_t unique_number = (mac ^ (mac >> 21) ^ (mac >> 42)) & 0x1FFFFF;
  char serial[16];
  snprintf(serial, sizeof(serial), "%012llX",
           static_cast<unsigned long long>(mac));

  engine_can->SetProductInformation(serial, 100, "Apres Engine Monitor",
                                    "CAN test", "1.0");
  engine_can->SetDeviceInformation(unique_number, 190, 50, 2046);
  engine_can->SetMode(tNMEA2000::N2km_NodeOnly, 22);
  engine_can->ExtendTransmitMessages(kTransmitPgns);
  engine_can->Open();

  can_status->set(engine_can->status());
  sensesp::event_loop()->onRepeat(10, []() { engine_can->poll(); });
  sensesp::event_loop()->onRepeat(1000, []() {
    can_status->set(engine_can->status());
  });
#endif
}

void connect_engine_can_rpm(sensesp::Frequency* rpm_source) {
#ifdef APRES_ENABLE_NMEA2000
  rpm_source->connect_to(new sensesp::LambdaConsumer<float>([](float rpm) {
        tN2kMsg message;
        SetN2kEngineParamRapid(message, 0, rpm);
        engine_can->SendMsg(message);
      }));
#else
  (void)rpm_source;
#endif
}
