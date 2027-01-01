#pragma once
#include "Common.h"

float BurnPlanning_EstimateAccel(const FlightTelemetry& data);
double BurnPlanning_StageTimeAtFrac(double T, double r, double x);
float BurnPlanning_EstimateBurnTime(const FlightTelemetry& data, double dv,
                                    float accelNow, double curStageDvUsed = 0.0);
