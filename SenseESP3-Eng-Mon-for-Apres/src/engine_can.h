#pragma once

#include "sensesp/transforms/frequency.h"

void setup_engine_can();
void connect_engine_can_rpm(sensesp::Frequency* rpm_source);
