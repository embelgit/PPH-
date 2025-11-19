#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(blood_loss_sensor, LOG_LEVEL_INF);

/* ---------------- ADC Configuration ---------------- */
#define ADC_NODE DT_NODELABEL(adc)
#define ADC_RESOLUTION         12
#define ADC_GAIN               ADC_GAIN_1_6
#define ADC_REFERENCE          ADC_REF_INTERNAL
#define ADC_ACQUISITION_TIME   ADC_ACQ_TIME_DEFAULT
#define ADC_CHANNEL_ID         1

#if defined(CONFIG_ADC_NRFX_SAADC)
#define ADC_INPUT_POS SAADC_CH_PSELP_PSELP_AnalogInput1
#else
#define ADC_INPUT_POS 1
#endif

static const struct device *adc_dev;
static int16_t sample_buffer;

/* ---------------- Calibration Table ---------------- */
#define CAL_POINTS 7
static const int cal_adc[CAL_POINTS] = {3165, 2735, 2170, 1900, 1500, 1130, 970};
static const float cal_ml[CAL_POINTS] = {0.0f, 2.0f, 6.0f, 10.0f, 14.0f, 16.0f, 20.0f};

#define MAX_BLOOD_ML 20.0f
#define SAMPLES_AVG 10
#define SMOOTH_WINDOW 8

static float smooth_buf[SMOOTH_WINDOW];
static int smooth_idx = 0;
static int smooth_filled = 0;

static struct adc_sequence sequence = {0};

/* ---------------- ADC Averaging ---------------- */
static int get_avg_adc(void)
{
    int sum = 0;
    int ret;
    int valid_samples = 0;

    for (int i = 0; i < SAMPLES_AVG; i++) {
        ret = adc_read(adc_dev, &sequence);
        if (ret != 0) {
            LOG_WRN("ADC read error: %d", ret);
            continue;
        }

        int val = sample_buffer;
        if (val < 0) val = 0;
        if (val > 4095) val = 4095;  // 12-bit max

        sum += val;
        valid_samples++;
        k_msleep(5);
    }

    if (valid_samples == 0) {
        return -1;
    }

    return sum / valid_samples;
}

/* ---------------- Linear Interpolation (ADC → mL) ---------------- */
static float interp_adc_to_ml(int adc)
{
    // Handle out of range cases
    if (adc >= cal_adc[0]) {
        return cal_ml[0];  // Return 0.0 mL
    }
    if (adc <= cal_adc[CAL_POINTS - 1]) {
        return cal_ml[CAL_POINTS - 1];  // Return max mL
    }

    // Linear interpolation between calibration points
    for (int i = 0; i < CAL_POINTS - 1; i++) {
        int a_hi = cal_adc[i];
        int a_lo = cal_adc[i + 1];

        if (adc <= a_hi && adc >= a_lo) {
            float ml_hi = cal_ml[i];
            float ml_lo = cal_ml[i + 1];

            // Linear interpolation formula
            float t = (float)(a_hi - adc) / (float)(a_hi - a_lo);
            return ml_hi + t * (ml_lo - ml_hi);
        }
    }

    // Fallback (should not reach here)
    return 0.0f;
}

/* ---------------- Rolling Smoothing Filter ---------------- */
static float smooth_ml(float new_val)
{
    smooth_buf[smooth_idx] = new_val;
    smooth_idx = (smooth_idx + 1) % SMOOTH_WINDOW;

    if (smooth_filled < SMOOTH_WINDOW) {
        smooth_filled++;
    }

    float sum = 0.0f;
    for (int i = 0; i < smooth_filled; i++) {
        sum += smooth_buf[i];
    }

    return sum / (float)smooth_filled;
}

/* ---------------- Initialization Function ---------------- */
static int init_adc(void)
{
    int ret;

    adc_dev = DEVICE_DT_GET(ADC_NODE);
    if (!device_is_ready(adc_dev)) {
        LOG_ERR("ADC device not ready");
        return -1;
    }

    struct adc_channel_cfg channel_cfg = {
        .gain             = ADC_GAIN,
        .reference        = ADC_REFERENCE,
        .acquisition_time = ADC_ACQUISITION_TIME,
        .channel_id       = ADC_CHANNEL_ID,
#if defined(CONFIG_ADC_NRFX_SAADC)
        .input_positive   = ADC_INPUT_POS,
#endif
    };

    ret = adc_channel_setup(adc_dev, &channel_cfg);
    if (ret != 0) {
        LOG_ERR("ADC channel setup failed: %d", ret);
        return ret;
    }

    // Initialize ADC sequence structure
    sequence.channels    = BIT(ADC_CHANNEL_ID);
    sequence.buffer      = &sample_buffer;
    sequence.buffer_size = sizeof(sample_buffer);
    sequence.resolution  = ADC_RESOLUTION;
    sequence.oversampling = 0;
    sequence.calibrate = false;

    LOG_INF("ADC initialized successfully");
    return 0;
}

/* ---------------- Main Function ---------------- */
void main(void)
{
    int ret;

    LOG_INF("=== PPH Cushion Pad Blood Loss Sensor ===");
    LOG_INF("Initializing...");

    // Initialize ADC
    ret = init_adc();
    if (ret != 0) {
        LOG_ERR("Failed to initialize ADC, halting");
        return;
    }

    // Initialize smoothing buffer
    for (int i = 0; i < SMOOTH_WINDOW; i++) {
        smooth_buf[i] = 0.0f;
    }

    LOG_INF("System ready. Starting measurements...");
    k_msleep(100);

    while (1) {
        /* --- Read ADC (averaged) --- */
        int adc_val = get_avg_adc();
        if (adc_val < 0) {
            LOG_WRN("Failed to read ADC");
            k_msleep(500);
            continue;
        }

        /* --- Convert ADC → mL --- */
        float raw_ml = interp_adc_to_ml(adc_val);

        /* --- Apply smoothing filter --- */
        float blood_ml = smooth_ml(raw_ml);

        // Clamp values to valid range
        if (blood_ml < 0.0f) blood_ml = 0.0f;
        if (blood_ml > MAX_BLOOD_ML) blood_ml = MAX_BLOOD_ML;

        // Format output
        int blood_int = (int)blood_ml;
        int blood_frac = (int)((blood_ml - (float)blood_int) * 100.0f);

        // Log results
        LOG_INF("Blood Loss: %d.%02d mL | ADC: %d | Raw: %d.%02d mL", 
                blood_int, blood_frac, adc_val,
                (int)raw_ml, (int)((raw_ml - (int)raw_ml) * 100.0f));

        k_msleep(300);
    }
}
