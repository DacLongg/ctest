#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BQ_CURRENT_CALIBRATION_DEFAULT_PPM              1000000UL
#define BQ_CURRENT_CALIBRATION_PPM_DEN                  1000000ULL
#define BQ_CC_GAIN_DEFAULT_RAW                          0x416F41F2      //0x413F67F5UL
#define BQ_CAPACITY_GAIN_DEFAULT_RAW                    0x4A881C6A      //0x4A59C710UL
#define BQ_IEEE754_SIGN_MASK                            0x80000000UL
#define BQ_IEEE754_EXP_MASK                             0x7F800000UL
#define BQ_IEEE754_MANT_MASK                            0x007FFFFFUL
#define BQ_IEEE754_MANT_HIDDEN_BIT                      0x00800000UL
#define BQ_IEEE754_MANT_OVERFLOW_BIT                    0x01000000UL

#define BMS_CURRENT_CALIBRATION_DEFAULT_PPM             1000000UL
#define BMS_CURRENT_CALIBRATION_MAX_DEVIATION_PPM       300000UL
#define BMS_CELL_COUNT                                  10U
#define BMS_BALANCE_START_DELTA_MV                      30U
#define BMS_BALANCE_STOP_DELTA_MV                       20U
#define BMS_BALANCE_SELECT_DELTA_MV                     20U
#define BMS_BALANCE_MIN_CELL_MV                         3800U

typedef enum {
    BMS_CURRENT_CALIBRATION_OK = 0,
    BMS_CURRENT_CALIBRATION_BAD_INPUT,
    BMS_CURRENT_CALIBRATION_ZERO_READING,
    BMS_CURRENT_CALIBRATION_DEVIATION_TOO_HIGH,
    BMS_CURRENT_CALIBRATION_WRITE_FAILED
} BMS_CurrentCalibrationStatus_t;

typedef struct {
    BMS_CurrentCalibrationStatus_t status;
    int32_t actual_mA;
    int32_t measured_mA;
    uint32_t deviation_ppm;
    uint32_t oldGain_ppm;
    uint32_t newGain_ppm;
} BMS_CurrentCalibrationResult_t;

typedef struct {
    const char *name;
    int32_t actual_mA;
    int32_t measured_mA;
} BMS_CurrentCalibrationTestCase_t;

typedef struct // 58B
{
    /* data */
    uint16_t cellNum[BMS_CELL_COUNT];         // 20B
    uint16_t minCellVoltage;
    uint16_t maxCellVoltage;
    uint16_t averageCellVoltage;
    uint16_t deltaCellVoltage;
}cellVoltages_t;

typedef struct {
    unsigned int passed;
    unsigned int failed;
} BMS_TestSummary_t;

static const char *BMS_CurrentCalibrationStatusToString(BMS_CurrentCalibrationStatus_t status)
{
    switch (status) {
    case BMS_CURRENT_CALIBRATION_OK:
        return "OK";
    case BMS_CURRENT_CALIBRATION_BAD_INPUT:
        return "BAD_INPUT";
    case BMS_CURRENT_CALIBRATION_ZERO_READING:
        return "ZERO_READING";
    case BMS_CURRENT_CALIBRATION_DEVIATION_TOO_HIGH:
        return "DEVIATION_TOO_HIGH";
    case BMS_CURRENT_CALIBRATION_WRITE_FAILED:
        return "WRITE_FAILED";
    default:
        return "UNKNOWN";
    }
}

static float BQ_RawToFloat(uint32_t raw_value)
{
    float value;

    memcpy(&value, &raw_value, sizeof(value));
    return value;
}

static uint32_t BMS_AbsCurrentU32(int32_t current_mA)
{
    if (current_mA < 0) {
        return (uint32_t)(-(current_mA + 1)) + 1UL;
    }

    return (uint32_t)current_mA;
}

static uint32_t bq76952_scaleIeee754RawByPpm(uint32_t raw_value, uint32_t gain_ppm)
{
    uint32_t sign;
    uint32_t exponent;
    uint64_t mantissa;

    if (gain_ppm == 0UL) {
        gain_ppm = BQ_CURRENT_CALIBRATION_DEFAULT_PPM;
    }

    exponent = (raw_value & BQ_IEEE754_EXP_MASK) >> 23U;
    if ((exponent == 0UL) || (exponent == 0xFFUL)) {
        return raw_value;
    }

    sign = raw_value & BQ_IEEE754_SIGN_MASK;
    mantissa = (uint64_t)BQ_IEEE754_MANT_HIDDEN_BIT |
               (uint64_t)(raw_value & BQ_IEEE754_MANT_MASK);
    mantissa = ((mantissa * (uint64_t)gain_ppm) +
                (BQ_CURRENT_CALIBRATION_PPM_DEN / 2ULL)) /
               BQ_CURRENT_CALIBRATION_PPM_DEN;

    if (mantissa == 0ULL) {
        return sign;
    }

    while (mantissa >= (uint64_t)BQ_IEEE754_MANT_OVERFLOW_BIT) {
        mantissa = (mantissa + 1ULL) >> 1U;
        exponent++;
        if (exponent >= 0xFFUL) {
            return sign | BQ_IEEE754_EXP_MASK;
        }
    }

    while ((mantissa < (uint64_t)BQ_IEEE754_MANT_HIDDEN_BIT) && (exponent > 1UL)) {
        mantissa <<= 1U;
        exponent--;
    }

    if (mantissa < (uint64_t)BQ_IEEE754_MANT_HIDDEN_BIT) {
        return sign;
    }

    return sign |
           (uint32_t)(exponent << 23U) |
           (uint32_t)(mantissa & BQ_IEEE754_MANT_MASK);
}

static bool bq76952_setCurrentSenseCalibration(uint32_t gain_ppm)
{
    uint32_t cc_gain_raw;
    uint32_t capacity_gain_raw;

    cc_gain_raw = bq76952_scaleIeee754RawByPpm(BQ_CC_GAIN_DEFAULT_RAW, gain_ppm);
    capacity_gain_raw = bq76952_scaleIeee754RawByPpm(BQ_CAPACITY_GAIN_DEFAULT_RAW, gain_ppm);

    /* Mock write: in firmware this is where the new raw values are written to BQ76952. */
    printf("  Mock write gain=%lu ppm (scale %.6f)\n",
           (unsigned long)gain_ppm,
           (double)gain_ppm / 1000000.0);
    printf("  CC Gain       : 0x%08lX -> 0x%08lX (%g -> %g)\n",
           (unsigned long)BQ_CC_GAIN_DEFAULT_RAW,
           (unsigned long)cc_gain_raw,
           (double)BQ_RawToFloat(BQ_CC_GAIN_DEFAULT_RAW),
           (double)BQ_RawToFloat(cc_gain_raw));
    printf("  Capacity Gain : 0x%08lX -> 0x%08lX (%g -> %g)\n",
           (unsigned long)BQ_CAPACITY_GAIN_DEFAULT_RAW,
           (unsigned long)capacity_gain_raw,
           (double)BQ_RawToFloat(BQ_CAPACITY_GAIN_DEFAULT_RAW),
           (double)BQ_RawToFloat(capacity_gain_raw));

    return true;
}

static bool BMS_CalibrateCurrent(int32_t actual_mA,
                                 int32_t measured_mA,
                                 BMS_CurrentCalibrationResult_t *result)
{
    BMS_CurrentCalibrationResult_t local = {0};
    uint32_t actual_abs;
    uint32_t measured_abs;
    uint32_t diff_abs;
    uint32_t old_gain;
    uint64_t numerator;

    old_gain = BMS_CURRENT_CALIBRATION_DEFAULT_PPM;

    local.actual_mA = actual_mA;
    local.measured_mA = measured_mA;
    local.oldGain_ppm = old_gain;
    local.newGain_ppm = old_gain;

    actual_abs = BMS_AbsCurrentU32(actual_mA);
    measured_abs = BMS_AbsCurrentU32(measured_mA);

    if (actual_abs == 0UL) {
        local.status = BMS_CURRENT_CALIBRATION_BAD_INPUT;
    } else if (measured_abs == 0UL) {
        local.status = BMS_CURRENT_CALIBRATION_ZERO_READING;
    } else {
        diff_abs = (actual_abs > measured_abs) ?
                   (actual_abs - measured_abs) :
                   (measured_abs - actual_abs);
        local.deviation_ppm = (uint32_t)((((uint64_t)diff_abs * 1000000ULL) +
                                          ((uint64_t)actual_abs / 2ULL)) /
                                         (uint64_t)actual_abs);

        if (local.deviation_ppm > BMS_CURRENT_CALIBRATION_MAX_DEVIATION_PPM) {
            local.status = BMS_CURRENT_CALIBRATION_DEVIATION_TOO_HIGH;
        } else {
            numerator = ((uint64_t)old_gain * (uint64_t)actual_abs) +
                        ((uint64_t)measured_abs / 2ULL);
            local.newGain_ppm = (uint32_t)(numerator / (uint64_t)measured_abs);

            if ((local.newGain_ppm == 0UL) ||
                !bq76952_setCurrentSenseCalibration(local.newGain_ppm)) {
                local.status = BMS_CURRENT_CALIBRATION_WRITE_FAILED;
            } else {
                local.status = BMS_CURRENT_CALIBRATION_OK;
            }
        }
    }

    if (result != NULL) {
        *result = local;
    }

    return local.status == BMS_CURRENT_CALIBRATION_OK;
}

static void BMS_PrintCurrentCalibrationResult(const BMS_CurrentCalibrationResult_t *result)
{
    printf("  Result: %s (%u)\n",
           BMS_CurrentCalibrationStatusToString(result->status),
           (unsigned int)result->status);
    printf("  actual=%ld mA, measured=%ld mA\n",
           (long)result->actual_mA,
           (long)result->measured_mA);
    printf("  deviation=%lu ppm (%.3f%%), oldGain=%lu ppm, newGain=%lu ppm\n",
           (unsigned long)result->deviation_ppm,
           (double)result->deviation_ppm / 10000.0,
           (unsigned long)result->oldGain_ppm,
           (unsigned long)result->newGain_ppm);
}

static void BMS_RunCurrentCalibrationTest(const char *name,
                                          int32_t actual_mA,
                                          int32_t measured_mA)
{
    BMS_CurrentCalibrationResult_t result;
    bool ok;

    printf("\n=== %s ===\n", name);
    ok = BMS_CalibrateCurrent(actual_mA, measured_mA, &result);
    BMS_PrintCurrentCalibrationResult(&result);
    printf("  return=%s\n", ok ? "true" : "false");
}

static bool ParseInt32(const char *text, int32_t *value)
{
    char *end;
    long parsed;

    errno = 0;
    parsed = strtol(text, &end, 10);
    if ((errno != 0) || (end == text) || (*end != '\0') ||
        (parsed < (long)INT32_MIN) || (parsed > (long)INT32_MAX)) {
        return false;
    }

    *value = (int32_t)parsed;
    return true;
}

float HexToFloat(uint32_t hexValue)
{
    float value;
    memcpy(&value, &hexValue, sizeof(float));
    return value;
}

static void BMS_UpdateCellStatistics(cellVoltages_t *cellVoltages)
{
    uint32_t voltage_sum = 0U;
    uint16_t min_voltage = UINT16_MAX;
    uint16_t max_voltage = 0U;

    if (cellVoltages == NULL) {
        return;
    }

    for (uint8_t i = 0U; i < BMS_CELL_COUNT; ++i) {
        uint16_t voltage = cellVoltages->cellNum[i];
        if(voltage == 0)
        {
            return;
        }

        voltage_sum += voltage;
        if ((voltage > 0U) && (voltage < min_voltage)) {
            min_voltage = voltage;
        }
        if (voltage > max_voltage) {
            max_voltage = voltage;
        }
    }

    cellVoltages->minCellVoltage = (min_voltage == UINT16_MAX) ? 0U : min_voltage;
    cellVoltages->maxCellVoltage = max_voltage;
    cellVoltages->averageCellVoltage = (uint16_t)(voltage_sum / BMS_CELL_COUNT);
    cellVoltages->deltaCellVoltage = cellVoltages->maxCellVoltage - cellVoltages->minCellVoltage;
}

static uint16_t BMS_UpdateBalancing(cellVoltages_t cellVoltages)
{
    uint16_t requested_mask = 0U;
    bool previous_selected = false;
    // static uint32_t g_last_balance_tick = 0;
    // bool balance_allowed;
    // static uint16_t g_last_logged_balance_mask;
    static bool balanceRequired = false;


    if (balanceRequired) {
        if (cellVoltages.deltaCellVoltage < 20) {
            balanceRequired = false;
        }
    } else if (cellVoltages.deltaCellVoltage >= 30) {
        balanceRequired = true;
    }

    if (!balanceRequired) {

        requested_mask = 0U;
        return requested_mask; 
    }

    for (uint8_t i = 0U; i < 10; ++i) {
        bool select_cell = false;

        if (cellVoltages.cellNum[i] < 3800) {
            select_cell = false;
        }

        if ((cellVoltages.cellNum[i] + 20) <= cellVoltages.maxCellVoltage &&
            cellVoltages.cellNum[i] < cellVoltages.maxCellVoltage) {
            select_cell = false;
        }

        if (cellVoltages.cellNum[i] >= (uint16_t)(cellVoltages.minCellVoltage + 20)) {
            select_cell = true;
        }

        if (select_cell) {
            requested_mask |= (uint16_t)(1U << i);
        } else {
            requested_mask &= (uint16_t)(1U << i);
        }
    }

    return requested_mask;
}

typedef struct {
    const char *name;
    uint16_t cells[BMS_CELL_COUNT];
    uint16_t expected_min;
    uint16_t expected_max;
    uint16_t expected_average;
    uint16_t expected_delta;
    bool keep_existing_statistics;
} BMS_CellStatisticsTestCase_t;

typedef struct {
    const char *name;
    uint16_t cells[BMS_CELL_COUNT];
    uint16_t expected_mask;
} BMS_BalancingTestCase_t;

static void BMS_TestExpectU16(BMS_TestSummary_t *summary,
                              const char *test_name,
                              const char *field_name,
                              uint16_t actual,
                              uint16_t expected)
{
    if (actual == expected) {
        summary->passed++;
        printf("  PASS %-38s %-18s = %u\n",
               test_name,
               field_name,
               (unsigned int)actual);
    } else {
        summary->failed++;
        printf("  FAIL %-38s %-18s expected=%u actual=%u\n",
               test_name,
               field_name,
               (unsigned int)expected,
               (unsigned int)actual);
    }
}

static cellVoltages_t BMS_MakeCellVoltages(const uint16_t cells[BMS_CELL_COUNT])
{
    cellVoltages_t cellVoltages = {0};

    for (uint8_t i = 0U; i < BMS_CELL_COUNT; ++i) {
        cellVoltages.cellNum[i] = cells[i];
    }

    return cellVoltages;
}

static cellVoltages_t BMS_MakeCellVoltagesWithStatistics(const uint16_t cells[BMS_CELL_COUNT])
{
    cellVoltages_t cellVoltages = BMS_MakeCellVoltages(cells);

    BMS_UpdateCellStatistics(&cellVoltages);
    return cellVoltages;
}

static void BMS_RunCellStatisticsTests(BMS_TestSummary_t *summary)
{
    static const BMS_CellStatisticsTestCase_t test_cases[] = {
        {
            "Nominal mixed cells",
            {4100U, 4050U, 3980U, 4000U, 4020U, 3990U, 4010U, 3970U, 4030U, 4040U},
            3970U,
            4100U,
            4019U,
            130U,
            false
        },
        {
            "All cells equal",
            {3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            3800U,
            3800U,
            3800U,
            0U,
            false
        },
        {
            "Zero cell keeps previous stats",
            {4100U, 4050U, 3980U, 4000U, 4020U, 0U, 4010U, 3970U, 4030U, 4040U},
            111U,
            222U,
            333U,
            444U,
            true
        },
    };

    printf("\n=== BMS_UpdateCellStatistics tests ===\n");
    for (size_t i = 0U; i < (sizeof(test_cases) / sizeof(test_cases[0])); ++i) {
        cellVoltages_t cellVoltages = BMS_MakeCellVoltages(test_cases[i].cells);

        if (test_cases[i].keep_existing_statistics) {
            cellVoltages.minCellVoltage = 111U;
            cellVoltages.maxCellVoltage = 222U;
            cellVoltages.averageCellVoltage = 333U;
            cellVoltages.deltaCellVoltage = 444U;
        }

        BMS_UpdateCellStatistics(&cellVoltages);
        BMS_TestExpectU16(summary,
                          test_cases[i].name,
                          "minCellVoltage",
                          cellVoltages.minCellVoltage,
                          test_cases[i].expected_min);
        BMS_TestExpectU16(summary,
                          test_cases[i].name,
                          "maxCellVoltage",
                          cellVoltages.maxCellVoltage,
                          test_cases[i].expected_max);
        BMS_TestExpectU16(summary,
                          test_cases[i].name,
                          "averageCellVoltage",
                          cellVoltages.averageCellVoltage,
                          test_cases[i].expected_average);
        BMS_TestExpectU16(summary,
                          test_cases[i].name,
                          "deltaCellVoltage",
                          cellVoltages.deltaCellVoltage,
                          test_cases[i].expected_delta);
    }
}

static void BMS_RunBalancingTests(BMS_TestSummary_t *summary)
{
    static const BMS_BalancingTestCase_t test_cases[] = {
        {
            "Even pack does not balance",
            {3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0000U
        },
        {
            "Does not start below 30mV",
            {3800U, 3800U, 3800U, 3825U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0000U
        },
        {
            "Starts at 30mV or more",
            {3800U, 3800U, 3800U, 3835U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0008U
        },
        {
            "Keeps balancing until below 20mV",
            {3800U, 3800U, 3800U, 3825U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0008U
        },
        {
            "Skips adjacent selected cells",
            {3800U, 3835U, 3836U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0002U
        },
        {
            "Stops below 20mV",
            {3800U, 3800U, 3800U, 3815U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0000U
        },
        {
            "Does not balance below 3800mV",
            {3700U, 3700U, 3795U, 3700U, 3700U, 3700U, 3700U, 3700U, 3700U, 3700U},
            0x0000U
        },
        {
            "Reset hysteresis state",
            {3800U, 3800U, 3800U, 3815U, 3800U, 3800U, 3800U, 3800U, 3800U, 3800U},
            0x0000U
        },
    };

    printf("\n=== BMS_UpdateBalancing tests ===\n");
    for (size_t i = 0U; i < (sizeof(test_cases) / sizeof(test_cases[0])); ++i) {
        cellVoltages_t cellVoltages = BMS_MakeCellVoltagesWithStatistics(test_cases[i].cells);
        uint16_t actual_mask = BMS_UpdateBalancing(cellVoltages);

        BMS_TestExpectU16(summary,
                          test_cases[i].name,
                          "requested_mask",
                          actual_mask,
                          test_cases[i].expected_mask);
    }
}

int main(int argc, char *argv[])
{
    static const BMS_CurrentCalibrationTestCase_t test_cases[] = {
        {"Exact reading", 10000, 10000},
        {"Measured lower, gain must increase", 10000, 9500},
        {"Measured higher, gain must decrease", 10000, 10800},
        {"Negative discharge current", -15000, -14400},
        {"Actual current is zero", 0, 10000},
        {"Measured current is zero", 10000, 0},
        {"Deviation is too high", 10000, 6000},
    };
    size_t i;
    int32_t actual_mA;
    int32_t measured_mA;
    BMS_TestSummary_t unit_tests = {0};

    if (argc == 3) {
        if (!ParseInt32(argv[1], &actual_mA) || !ParseInt32(argv[2], &measured_mA)) {
            fprintf(stderr, "Usage: %s [actual_mA measured_mA]\n", argv[0]);
            return 1;
        }

        BMS_RunCurrentCalibrationTest("Command line test", actual_mA, measured_mA);
        return 0;
    }

    if (argc != 1) {
        fprintf(stderr, "Usage: %s [actual_mA measured_mA]\n", argv[0]);
        return 1;
    }

    printf("BMS current calibration principle test\n");
    printf("Max accepted deviation: %lu ppm (%.1f%%)\n",
           (unsigned long)BMS_CURRENT_CALIBRATION_MAX_DEVIATION_PPM,
           (double)BMS_CURRENT_CALIBRATION_MAX_DEVIATION_PPM / 10000.0);

    for (i = 0; i < (sizeof(test_cases) / sizeof(test_cases[0])); i++) {
        BMS_RunCurrentCalibrationTest(test_cases[i].name,
                                      test_cases[i].actual_mA,
                                      test_cases[i].measured_mA);
    }

    BMS_RunCellStatisticsTests(&unit_tests);
    BMS_RunBalancingTests(&unit_tests);
    printf("\nBMS unit test summary: %u passed, %u failed\n",
           unit_tests.passed,
           unit_tests.failed);

    printf("\nRun custom test: %s <actual_mA> <measured_mA>\n", argv[0]);
    if (unit_tests.failed != 0U) {
        return 1;
    }

    return 0;
}
