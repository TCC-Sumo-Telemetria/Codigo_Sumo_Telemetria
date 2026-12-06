#ifndef LIB_DETECTORS_HPP_
#define LIB_DETECTORS_HPP_

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <QTRSensors.h>
#include <map>
#include <GlobalDefs.hpp>
#include <Arduino.h>
#include "NVSHandler.hpp"

enum class QTRCalibrate : unsigned char {
  kUseNVS,
  kCalibrate
};

class Detector {
  public:
    EventGroupHandle_t event_group = nullptr;
    Detector() = default;
    virtual ~Detector() { if (event_group) vEventGroupDelete(event_group); }
    Detector(const Detector&) = delete;
    Detector& operator=(const Detector&) = delete;
    virtual bool Init() { event_group = xEventGroupCreate(); return event_group != nullptr; }
    virtual void Detect() = 0;
};

class EnemyDetector : public Detector {
  public:
    EnemyDetector() = default;
    bool Init();
    void Detect() override; 
};

class LineDetector : public Detector {
  private:
    QTRSensors qtr;
    uint16_t qtr_values[QTR_COUNT];
    // Isso deveria ser visível ao usuário?
    const char* kMinOnKeys[QTR_COUNT] = {"min_on_1", "min_on_2"};
    const char* kMaxOnKeys[QTR_COUNT] = {"max_on_1", "max_on_2"};
    const char* kMinOffKeys[QTR_COUNT] = {"min_off_1", "min_off_2"};
    const char* kMaxOffKeys[QTR_COUNT] = {"max_off_1", "max_off_2"};
    //NVSHandler *nvs;

  public:
    LineDetector();
    void Calibrate(QTRCalibrate option, NVSHandler &nvs);
    void Detect() override;
};

#endif