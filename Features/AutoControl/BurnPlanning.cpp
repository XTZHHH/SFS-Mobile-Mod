#include "BurnPlanning.h"
#include <algorithm>
#include <cmath>

float BurnPlanning_EstimateAccel(const FlightTelemetry& data) {
    if (data.maxTWR > 0.1f && data.localGravity > 0.1f) {
        return data.maxTWR * data.localGravity;
    }
    if (data.maxThrust > 1.0f && data.mass > 0.1f) {
        return data.maxThrust / data.mass;
    }
    return 15.0f;
}

double BurnPlanning_StageTimeAtFrac(double T, double r, double x) {
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return T;
    if (!std::isfinite(r) || r <= 1.000001) return T * x;
    double L = std::log(r);
    return T * (1.0 - std::exp(-x * L)) / (1.0 - 1.0 / r);
}

float BurnPlanning_EstimateBurnTime(const FlightTelemetry& data, double dv,
                                    float accelNow, double curStageDvUsed) {
    if (!(dv > 0.0)) return 0.0f;

    double remain = dv;
    double total = 0.0;
    bool usedStage = false;

    int n = data.dvStageCount;
    if (data.dvValid && n > 0) {
        for (int i = 0; i < n && i < 8 && remain > 0.05; i++) {
            double sDV = (double)data.dvStageValues[i];
            double sT = (double)data.dvStageBurnTime[i];
            if (sDV <= 0.5 || sT <= 0.05) continue;

            double r = (double)data.dvStageMassRatio[i];
            double used = (i == 0) ? std::min(curStageDvUsed, sDV) : 0.0;
            if (used < 0.0) used = 0.0;
            double avail = sDV - used;
            if (avail <= 0.05) continue;

            double use = std::min(remain, avail);
            double t0 = BurnPlanning_StageTimeAtFrac(sT, r, used / sDV);
            double t1 = BurnPlanning_StageTimeAtFrac(sT, r, (used + use) / sDV);
            double tStage = t1 - t0;
            if (tStage > 0.0) total += tStage;

            remain -= use;
            usedStage = true;
        }
    }

    if (remain > 0.05) {
        double a = (accelNow > 0.5f) ? (double)accelNow : 0.5;
        total += remain / a;
    }
    if (!usedStage && total <= 0.0) {
        double a = (accelNow > 0.5f) ? (double)accelNow : 0.5;
        total = dv / a;
    }
    return (float)total;
}
