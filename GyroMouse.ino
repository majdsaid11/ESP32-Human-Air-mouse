#include <Arduino.h>
#include <Wire.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <BLEAdvertising.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

// ============================================================================
// ESP32 Human-Friendly 6DOF Air Mouse v2 - Hybrid Pointer + TV Focus
//
// الفكرة الأساسية:
// 1) الدوران يبقى المصدر الأسرع والأدق لحركة المعصم.
// 2) حركة الذراع الخطية لا تُحوّل مباشرةً من التسارع إلى سرعة مؤشر؛
//    بل تُدمج مرة واحدة إلى "سرعة يد افتراضية" مع ZUPT وتسريب محسوب.
// 3) Quaternion يحوّل الحركة إلى مرجع ثابت مأخوذ لحظة المعايرة، لذلك
//    لا تتغير دلالة X/Y/Z كلما دارت اليد في الفراغ.
// 4) 1€ Filter يقلل الرجفة عند الحركة البطيئة ويقلل التأخير عند الحركة السريعة.
// 5) المناطق الميتة والمنحنيات شعاعية، لذلك لا تضعف الحركة القطرية.
// ============================================================================

struct Vec2 {
  float x;
  float y;
};

struct Vec3 {
  float x;
  float y;
  float z;
};

struct Quaternion {
  float w;
  float x;
  float y;
  float z;
};

// يجب أن تبقى الأنواع قبل أول دالة داخل ملف Arduino .ino.
struct ImuSample {
  // بعد تحويل اتجاه تركيب الحساس وطرح ACCEL_BIAS_G فقط.
  Vec3 accelMeasuredG;

  // بعد طرح الانحياز الذاتي المتعلَّم في محاور جسم الحساس.
  Vec3 accelCorrectedG;

  // بعد معايرة الجايرو والانحياز الذاتي.
  Vec3 gyroDps;
};

struct Mixer3 {
  float x;
  float y;
  float z;
};

struct ButtonDebounce {
  bool stablePressed = false;
  bool lastRawPressed = false;
  uint32_t rawChangedAtMs = 0;
};

struct TouchChannelState {
  uint8_t pin = 0;
  float baseline = 0.0f;
  float filtered = 0.0f;

  // العتبات تُحسب تلقائياً من ضجيج كل حلقة أثناء الإقلاع.
  float pressDrop = 0.0f;
  float releaseDrop = 0.0f;

  bool enabled = false;
  bool stableTouched = false;
  bool lastRawTouched = false;
  uint32_t rawChangedAtMs = 0;
};

struct ActionTouchGestureState {
  bool previousTouched = false;
  bool holdTriggered = false;
  bool waitingSecondTap = false;
  bool secondTapCandidate = false;
  uint32_t pressedAtMs = 0;
  uint32_t firstTapReleasedAtMs = 0;
};

struct ScrollTouchGestureState {
  // يمنع إعادة إرسال السهم أثناء بقاء الإصبع على الحلقة.
  // لا يُقبل أمر جديد إلا بعد رفع الإصبع ثم اللمس من جديد.
  bool previousTouched = false;
};

struct OneEuroAxisState {
  bool initialized = false;
  float previousRaw = 0.0f;
  float filteredValue = 0.0f;
  float filteredDerivative = 0.0f;
};

struct OneEuroVec3State {
  OneEuroAxisState x;
  OneEuroAxisState y;
  OneEuroAxisState z;
};

enum class AxisSource : uint8_t {
  X = 0,
  Y = 1,
  Z = 2
};

struct MotionMailbox {
  float deltaX = 0.0f;
  float deltaY = 0.0f;
  bool resetRemainder = false;
};

enum class ActionTouchEvent : uint8_t {
  None = 0,
  SelectFocused,
  Back,
  Options
};

// ملاحظة Arduino IDE:
// MotionMailbox وActionTouchEvent موجودان قبل أول دالة عمداً، لأن Arduino
// يولّد prototypes تلقائياً، ووضع النوع بعد أول دالة يسبب does not name a type.

namespace Settings {

// ------------------------- الجهاز والتوصيل -------------------------
constexpr char DEVICE_NAME[] = "ESP32 Human Air Mouse Touch";

constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint32_t I2C_FREQUENCY = 400000;

constexpr uint8_t BUTTON_COUNT = 4;
constexpr int BUTTON_PINS[BUTTON_COUNT] = {25, 26, 27, 32};
constexpr uint8_t BUTTON_MASKS[BUTTON_COUNT] = {0x01, 0x02, 0x04, 0x08};
constexpr uint32_t BUTTON_DEBOUNCE_MS = 20;

// ------------------------- حلقات اللمس Capacitive Touch -------------------------
// ESP32 الكلاسيكية: كل حلقة تحتاج سلكاً واحداً فقط، من دون GND.
constexpr uint8_t TOUCH_SCROLL_UP_PIN = 13;     // الحلقة العلوية
constexpr uint8_t TOUCH_SCROLL_DOWN_PIN = 14;   // الحلقة السفلية
constexpr uint8_t TOUCH_ACTION_PIN = 4;         // D4: Select / Back / Android Menu

constexpr uint32_t TOUCH_STARTUP_SETTLE_MS = 2500;
constexpr uint16_t TOUCH_CALIBRATION_SAMPLES = 180;
constexpr uint32_t TOUCH_CALIBRATION_SAMPLE_MS = 5;

// القيم اليدوية التالية هي القيم التي نجحت في اختبار الحلقات الفعلي:
// GPIO13 = UP، GPIO14 = DOWN، GPIO4 = ACTION / ENTER.
// لا نحسب عتبة الضغط تلقائياً من الضجيج لأن ذلك سبّب ضغطات وهمية.
constexpr float TOUCH_FILTER_ALPHA = 0.72f;
constexpr float TOUCH_BASELINE_ALPHA = 0.0008f;
constexpr float TOUCH_UP_PRESS_DROP = 60.0f;
constexpr float TOUCH_DOWN_PRESS_DROP = 30.0f;
constexpr float TOUCH_ACTION_PRESS_DROP = 50.0f;
constexpr float TOUCH_RELEASE_FRACTION = 0.45f;
constexpr uint32_t TOUCH_DEBOUNCE_MS = 45;

// اتركه مفعلاً أثناء التجربة الأولى. يعرض القراءات في Serial Monitor.
constexpr uint32_t TOUCH_DEBUG_PRINT_HZ = 4;

// الحلقة D4 على Nokia / Android TV:
// لمسة قصيرة = Enter/Select فور رفع الإصبع، من دون انتظار Double Tap.
// ضغط متوسط = Android Back.
// ضغط طويل جداً = Android Menu/Options.
// إلغاء Double Tap يزيل تأخير 330ms الذي كان يجعل الزر يبدو ثقيلاً.
constexpr uint32_t ACTION_BACK_HOLD_MS = 480;
constexpr uint32_t ACTION_MENU_HOLD_MS = 1250;

// زرا التنقل: كل لمسة جديدة ترسل خطوة واحدة فقط.
// إبقاء الإصبع على الحلقة لا يكرر السهم نهائياً.

// وضع Hybrid Focus Follow:
// المؤشر يبقى يتحرك، وبنفس الوقت اتجاه حركة اليد يولّد D-pad خطوة بخطوة،
// فيكبر العنصر صاحب الـFocus مثل استخدام الريموت. هذه محاكاة اتجاهية وليست
// معرفة حقيقية للعنصر الموجود تحت المؤشر.
constexpr bool ENABLE_POINTER_MOVEMENT = true;
constexpr bool ENABLE_MOTION_FOCUS = true;
constexpr float FOCUS_TRIGGER_X = 22.0f;
constexpr float FOCUS_TRIGGER_Y = 17.0f;
constexpr float FOCUS_AXIS_DOMINANCE = 1.12f;
constexpr float FOCUS_ACCUM_LIMIT = 70.0f;
constexpr float FOCUS_IDLE_DECAY = 0.82f;
constexpr float FOCUS_IDLE_DELTA = 0.35f;
constexpr uint32_t FOCUS_STEP_COOLDOWN_MS = 115;

// USB HID Keyboard usage IDs. Android TV يتعامل معها مثل أزرار الريموت.
constexpr uint8_t KEYBOARD_ENTER = 0x28;
constexpr uint8_t KEYBOARD_ARROW_RIGHT = 0x4F;
constexpr uint8_t KEYBOARD_ARROW_LEFT = 0x50;
constexpr uint8_t KEYBOARD_ARROW_DOWN = 0x51;
constexpr uint8_t KEYBOARD_ARROW_UP = 0x52;

// Back وMenu يُرسلان من Consumer Control لأن Android يربطهما مباشرة
// مع KEYCODE_BACK وKEYCODE_MENU.
constexpr uint16_t CONSUMER_BACK_USAGE = 0x0224; // AC Back
constexpr uint16_t CONSUMER_MENU_USAGE = 0x0040; // Menu

// نُبقي النبضة مدة واضحة كي لا يتجاهلها الـTV Box.
constexpr uint32_t MOUSE_PULSE_HOLD_MS = 40;
constexpr uint32_t KEYBOARD_PULSE_HOLD_MS = 30;
constexpr uint32_t CONSUMER_PULSE_HOLD_MS = 55;

// ------------------------- ضوء حالة المعايرة -------------------------
// هذه النسخة مخصصة للـ ESP32 الكلاسيكية (ESP32-WROOM-32 / DevKit).
// معظم لوحات DevKit المشابهة تستعمل LED أزرق عادي على GPIO 2.
// إذا كان LED لوحتك على رجل أخرى غيّر STATUS_LED_PIN فقط.
constexpr bool ENABLE_CALIBRATION_STATUS_LED = true;
#ifdef LED_BUILTIN
constexpr uint8_t STATUS_LED_PIN = LED_BUILTIN;
#else
constexpr uint8_t STATUS_LED_PIN = 2;
#endif
// في معظم النسخ يضيء LED عند HIGH. اعكسها إلى false إذا كان يعمل بالعكس.
constexpr bool STATUS_LED_ACTIVE_HIGH = true;

// ------------------------- معدل العمل -------------------------
// 125Hz كافٍ جداً للماوس ويترك هامشاً واسعاً للـESP32 والـBLE.
constexpr uint32_t SAMPLE_RATE_HZ = 125;
constexpr uint32_t SAMPLE_PERIOD_MS = 1000 / SAMPLE_RATE_HZ;
constexpr uint32_t DEBUG_PRINT_HZ = 1; // 0 لتعطيل الطباعة

static_assert(1000 % SAMPLE_RATE_HZ == 0,
              "SAMPLE_RATE_HZ must divide 1000 exactly");

// ------------------------- اتجاه تركيب الحساس -------------------------
// بعد هذه الخريطة يجب أن يكون:
// X = يمين، Y = أعلى، Z = عمودي على سطح الحساس.
constexpr AxisSource MOUNT_X_SOURCE = AxisSource::X;
constexpr AxisSource MOUNT_Y_SOURCE = AxisSource::Y;
constexpr AxisSource MOUNT_Z_SOURCE = AxisSource::Z;

constexpr float MOUNT_X_SIGN = +1.0f;
constexpr float MOUNT_Y_SIGN = +1.0f;
constexpr float MOUNT_Z_SIGN = +1.0f;

constexpr Vec3 ACCEL_BIAS_G = {0.0f, 0.0f, 0.0f};

// ------------------------- اتجاه خرج المؤشر -------------------------
constexpr float OUTPUT_X_DIRECTION = -1.0f;
constexpr float OUTPUT_Y_DIRECTION = -1.0f;
constexpr bool SWAP_OUTPUT_AXES = false;

// ------------------------- تشغيل مصادر الحركة -------------------------
constexpr bool ENABLE_ROTATION_MOVEMENT = true;
constexpr bool ENABLE_TRANSLATION_MOVEMENT = true;

// ------------------------- 1€ Filter -------------------------
// الجايرو: ثابت عند السرعات البطيئة وسريع الاستجابة عند التسارع.
constexpr float GYRO_ONE_EURO_MIN_CUTOFF_HZ = 2.40f;
constexpr float GYRO_ONE_EURO_BETA = 0.012f;
constexpr float GYRO_ONE_EURO_D_CUTOFF_HZ = 1.0f;

// التسارع الخطي: تنعيم أكبر قليلاً لأنه أكثر ضجيجاً من الجايرو.
constexpr float ACCEL_ONE_EURO_MIN_CUTOFF_HZ = 2.00f;
constexpr float ACCEL_ONE_EURO_BETA = 0.70f;
constexpr float ACCEL_ONE_EURO_D_CUTOFF_HZ = 1.0f;

// ------------------------- Fusion / Quaternion -------------------------
// لا يوجد Magnetometer، لذلك yaw مطلق غير متاح، لكن الماوس نسبي.
// المرجع يُثبَّت لحظة المعايرة، وتصحيح الجاذبية يثبت Roll/Pitch.
constexpr float ATTITUDE_KP_MOVING = 0.22f;
constexpr float ATTITUDE_KP_STILL = 3.20f;
constexpr float ATTITUDE_ACCEL_VALID_MIN_G = 0.72f;
constexpr float ATTITUDE_ACCEL_VALID_MAX_G = 1.30f;
constexpr float ATTITUDE_ACCEL_REJECT_DELTA_G = 0.22f;
constexpr float ATTITUDE_LINEAR_REJECT_G = 0.16f;

// ------------------------- الدوران -> المؤشر -------------------------
// القيم تعمل على الجايرو بعد تحويله إلى مرجع وضع اليد عند المعايرة.
// أبقينا المزج قريباً من نسختك السابقة كي لا نخسر جودة حركة المعصم.
constexpr Mixer3 ROTATION_TO_MOUSE_X = {
  0.30f,
  0.08f,
  1.00f
};

constexpr Mixer3 ROTATION_TO_MOUSE_Y = {
  0.12f,
  1.00f,
  0.08f
};

// المنطقة الميتة شعاعية بعد المزج، وليست لكل محور منفرداً.
constexpr float ROTATION_DEAD_ZONE_DPS = 0.34f;
constexpr float ROTATION_FULL_SPEED_DPS = 170.0f;
constexpr float ROTATION_BASE_GAIN = 1.10f;
constexpr float ROTATION_HIGH_SPEED_EXTRA_GAIN = 1.35f;
constexpr float ROTATION_PIXELS_PER_DEGREE_X = 7.10f;
constexpr float ROTATION_PIXELS_PER_DEGREE_Y = 7.10f;

// ------------------------- الحركة الخطية -> المؤشر -------------------------
// هذه المحاور في "مرجع المعايرة"، وليس في جسم الحساس المتغير مع دوران اليد.
constexpr Mixer3 TRANSLATION_TO_MOUSE_X = {
  1.00f,
  0.08f,
  0.10f
};

constexpr Mixer3 TRANSLATION_TO_MOUSE_Y = {
  0.08f,
  1.00f,
  0.26f
};

// التسارع لا يصبح سرعة مؤشر مباشرة. أولاً ندمجه إلى سرعة يد افتراضية.
constexpr float TRANSLATION_ACCEL_DEAD_ZONE_G = 0.020f;
constexpr float TRANSLATION_ACTIVE_DRAG_PER_SECOND = 1.25f;
constexpr float TRANSLATION_COAST_DRAG_PER_SECOND = 6.20f;
constexpr float TRANSLATION_DRAG_FULL_ACTIVITY_G = 0.10f;
constexpr float TRANSLATION_MAX_VELOCITY_G_SECONDS = 0.22f;
constexpr float TRANSLATION_REBOUND_STOP_G_SECONDS = 0.014f;
constexpr float TRANSLATION_MIN_VELOCITY_G_SECONDS = 0.0018f;

constexpr float TRANSLATION_FULL_SPEED_G_SECONDS = 0.085f;
constexpr float TRANSLATION_BASE_GAIN = 0.90f;
constexpr float TRANSLATION_HIGH_SPEED_EXTRA_GAIN = 1.20f;
constexpr float TRANSLATION_PIXELS_PER_G_SECOND_X = 14500.0f;
constexpr float TRANSLATION_PIXELS_PER_G_SECOND_Y = 14500.0f;

// Feed-forward صغير فقط في اتجاه الدفع، وليس أثناء فرملة اليد.
constexpr float TRANSLATION_FEED_FORWARD_PPS_PER_G = 280.0f;

// عندما يتعارض تقدير التسارع مع حركة المعصم، نعطي الأولوية للجايرو.
constexpr float CONFLICT_TRANSLATION_MIN_SCALE = 0.25f;
constexpr float ALIGNED_MOTION_EXTRA_GAIN = 0.08f;
constexpr float MAX_CURSOR_SPEED_PPS = 6200.0f;

// ------------------------- السكون ومنع الدرفت -------------------------
constexpr bool ENABLE_ACCEL_AUTO_ZERO = true;
constexpr bool ENABLE_GYRO_AUTO_ZERO = true;
constexpr bool RESET_FRACTION_WHEN_STILL = true;

constexpr float STILL_GYRO_MAX_DPS = 0.85f;
constexpr float STILL_LINEAR_ACCEL_MAX_G = 0.050f;
constexpr uint32_t STILLNESS_HOLD_MS = 240;

constexpr float ACCEL_AUTO_ZERO_TIME_CONSTANT_S = 1.80f;
constexpr float GYRO_AUTO_ZERO_TIME_CONSTANT_S = 4.00f;
constexpr float MAX_AUTO_ACCEL_BIAS_G = 0.12f;
constexpr float MAX_AUTO_GYRO_TRIM_DPS = 2.00f;

constexpr float STATIONARY_ZERO_G = 0.026f;
constexpr float REMAINDER_RESET_SPEED_PPS = 0.25f;

// ------------------------- حماية من القراءات الشاذة -------------------------
constexpr float MAX_LINEAR_ACCEL_G = 1.80f;
constexpr float MAX_DELTA_TIME_S = 0.030f;
constexpr uint8_t MAX_CONSECUTIVE_IMU_ERRORS = 12;

// ------------------------- إعدادات MPU -------------------------
constexpr uint8_t MPU_ADDRESS_1 = 0x68;
constexpr uint8_t MPU_ADDRESS_2 = 0x69;

constexpr uint8_t REG_SMPLRT_DIV    = 0x19;
constexpr uint8_t REG_CONFIG        = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;
constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;
constexpr uint8_t REG_ACCEL_XOUT_H  = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2    = 0x6C;
constexpr uint8_t REG_WHO_AM_I      = 0x75;

// DLPF_CFG=3: تقريباً 42Hz gyro و44Hz accel على MPU6050.
constexpr uint8_t MPU_DLPF_CFG = 3;
constexpr uint8_t MPU_SAMPLE_DIVIDER =
    static_cast<uint8_t>((1000 / SAMPLE_RATE_HZ) - 1);

// ±500dps يمنع قصّ حركات المعصم/الذراع السريعة مع دقة جيدة.
constexpr uint8_t GYRO_FS_SEL = 1;
constexpr float GYRO_LSB_PER_DPS = 65.5f;

// ±4g يمنع قصّ ضربات حركة الذراع السريعة.
constexpr uint8_t ACCEL_FS_SEL = 1;
constexpr float ACCEL_LSB_PER_G = 8192.0f;

constexpr uint16_t GYRO_CALIBRATION_SAMPLES = 420;
constexpr uint16_t ATTITUDE_INIT_SAMPLES = 140;
constexpr float MAX_GYRO_CALIBRATION_STDDEV_DPS = 1.20f;

// ------------------------- Bluetooth HID -------------------------
constexpr uint8_t MOUSE_REPORT_ID = 1;
constexpr uint8_t KEYBOARD_REPORT_ID = 2;
constexpr uint8_t CONSUMER_REPORT_ID = 3;

} // namespace Settings

// ============================================================================
// ضوء حالة المعايرة: مطفأ أثناء المعايرة، أزرق ثابت عندما يصبح الماوس جاهزاً
// ============================================================================

void setCalibrationStatusLed(bool calibrationFinished) {
  if (!Settings::ENABLE_CALIBRATION_STATUS_LED) {
    return;
  }

  static bool initialized = false;
  if (!initialized) {
    pinMode(Settings::STATUS_LED_PIN, OUTPUT);
    initialized = true;
  }

  const bool pinHigh =
      calibrationFinished == Settings::STATUS_LED_ACTIVE_HIGH;
  digitalWrite(Settings::STATUS_LED_PIN, pinHigh ? HIGH : LOW);
}

// ============================================================================
// حالة التشغيل
// ============================================================================

struct RuntimeState {
  uint8_t mpuAddress = Settings::MPU_ADDRESS_1;
  uint8_t whoAmI = 0;

  volatile bool bluetoothConnected = false;
  volatile bool restartAdvertisingRequested = false;
  volatile bool sensorReady = false;
  volatile bool recalibrateRequested = false;
  volatile bool connectionMessagePending = false;
  volatile bool disconnectionMessagePending = false;

  Vec3 rawGyroOffsetDps = {0.0f, 0.0f, 0.0f};
  Vec3 gyroAutoTrimDps = {0.0f, 0.0f, 0.0f};
  Vec3 accelAutoBiasBodyG = {0.0f, 0.0f, 0.0f};

  Quaternion orientation = {1.0f, 0.0f, 0.0f, 0.0f};
  Quaternion referenceOrientation = {1.0f, 0.0f, 0.0f, 0.0f};
  Vec3 gravityInReferenceG = {0.0f, 0.0f, 1.0f};

  OneEuroVec3State gyroFilter;
  OneEuroVec3State linearAccelFilter;

  Vec3 filteredGyroBodyDps = {0.0f, 0.0f, 0.0f};
  Vec3 filteredLinearAccelReferenceG = {0.0f, 0.0f, 0.0f};
  Vec2 translationVelocityGSeconds = {0.0f, 0.0f};

  uint32_t stillnessStartedAtMs = 0;
  bool stationary = false;
  uint8_t consecutiveImuErrors = 0;

  ButtonDebounce gloveButtons[Settings::BUTTON_COUNT];

  volatile bool releaseAllInputsRequested = false;
};

struct TouchRuntimeState {
  TouchChannelState scrollUp;
  TouchChannelState scrollDown;
  TouchChannelState action;
  ActionTouchGestureState actionGesture;
  ScrollTouchGestureState scrollUpGesture;
  ScrollTouchGestureState scrollDownGesture;
};

RuntimeState state;
TouchRuntimeState touchState;
MotionMailbox motionMailbox;
portMUX_TYPE motionMailboxMux = portMUX_INITIALIZER_UNLOCKED;

BLEHIDDevice* hidDevice = nullptr;
BLECharacteristic* mouseInputReport = nullptr;
BLECharacteristic* keyboardInputReport = nullptr;
BLECharacteristic* consumerInputReport = nullptr;

// ============================================================================
// Bluetooth HID report
// ============================================================================

struct __attribute__((packed)) MouseReport {
  uint8_t buttons;
  int8_t x;
  int8_t y;
  int8_t wheel;
};

struct __attribute__((packed)) KeyboardReport {
  uint8_t modifiers;
  uint8_t reserved;
  uint8_t keys[6];
};

struct __attribute__((packed)) ConsumerReport {
  uint16_t usage;
};

static const uint8_t HID_REPORT_MAP[] = {
  // ---------------- Mouse: Report ID 1 ----------------
  0x05, 0x01,        // Usage Page: Generic Desktop
  0x09, 0x02,        // Usage: Mouse
  0xA1, 0x01,        // Collection: Application
  0x85, 0x01,        // Report ID: 1
  0x09, 0x01,        // Usage: Pointer
  0xA1, 0x00,        // Collection: Physical

  0x05, 0x09,        // Usage Page: Buttons
  0x19, 0x01,
  0x29, 0x04,        // Buttons 1..4
  0x15, 0x00,
  0x25, 0x01,
  0x95, 0x04,
  0x75, 0x01,
  0x81, 0x02,

  0x95, 0x01,        // Padding
  0x75, 0x04,
  0x81, 0x03,

  0x05, 0x01,        // X, Y, Wheel
  0x09, 0x30,
  0x09, 0x31,
  0x09, 0x38,
  0x15, 0x81,
  0x25, 0x7F,
  0x75, 0x08,
  0x95, 0x03,
  0x81, 0x06,

  0xC0,
  0xC0,

  // ---------------- Keyboard: Report ID 2 ----------------
  0x05, 0x01,        // Usage Page: Generic Desktop
  0x09, 0x06,        // Usage: Keyboard
  0xA1, 0x01,        // Collection: Application
  0x85, 0x02,        // Report ID: 2

  0x05, 0x07,        // Usage Page: Keyboard/Keypad
  0x19, 0xE0,
  0x29, 0xE7,
  0x15, 0x00,
  0x25, 0x01,
  0x75, 0x01,
  0x95, 0x08,
  0x81, 0x02,        // Modifier bits

  0x95, 0x01,
  0x75, 0x08,
  0x81, 0x03,        // Reserved byte

  0x95, 0x06,
  0x75, 0x08,
  0x15, 0x00,
  0x25, 0x65,
  0x05, 0x07,
  0x19, 0x00,
  0x29, 0x65,
  0x81, 0x00,        // Six keycodes

  0xC0,

  // ---------------- Consumer Control: Report ID 3 ----------------
  // Android maps AC Back (0x0224) to KEYCODE_BACK and Menu (0x0040)
  // to KEYCODE_MENU. The report carries one 16-bit Consumer usage.
  0x05, 0x0C,        // Usage Page: Consumer
  0x09, 0x01,        // Usage: Consumer Control
  0xA1, 0x01,        // Collection: Application
  0x85, 0x03,        // Report ID: 3
  0x15, 0x00,        // Logical Minimum: 0
  0x26, 0xFF, 0x03,  // Logical Maximum: 0x03FF
  0x19, 0x00,        // Usage Minimum: 0
  0x2A, 0xFF, 0x03,  // Usage Maximum: 0x03FF
  0x75, 0x10,        // Report Size: 16 bits
  0x95, 0x01,        // Report Count: 1
  0x81, 0x00,        // Input: Data, Array, Absolute
  0xC0
};

class MouseServerCallbacks : public BLEServerCallbacks {
 public:
  void onConnect(BLEServer* server) override {
    (void)server;
    state.bluetoothConnected = true;
    state.connectionMessagePending = true;
  }

  void onDisconnect(BLEServer* server) override {
    (void)server;
    state.bluetoothConnected = false;
    state.restartAdvertisingRequested = true;
    state.disconnectionMessagePending = true;
  }
};

void sendMouseReport(int8_t x, int8_t y, uint8_t buttons, int8_t wheel = 0) {
  if (!state.bluetoothConnected || mouseInputReport == nullptr) {
    return;
  }

  MouseReport report = {buttons, x, y, wheel};
  mouseInputReport->setValue(
      reinterpret_cast<uint8_t*>(&report),
      sizeof(report));
  mouseInputReport->notify();
}

void sendKeyboardReport(uint8_t keycode, uint8_t modifiers = 0) {
  if (!state.bluetoothConnected || keyboardInputReport == nullptr) {
    return;
  }

  KeyboardReport report = {modifiers, 0, {0, 0, 0, 0, 0, 0}};
  report.keys[0] = keycode;

  keyboardInputReport->setValue(
      reinterpret_cast<uint8_t*>(&report),
      sizeof(report));
  keyboardInputReport->notify();
}

void sendConsumerReport(uint16_t usage) {
  if (!state.bluetoothConnected || consumerInputReport == nullptr) {
    return;
  }

  ConsumerReport report = {usage};
  consumerInputReport->setValue(
      reinterpret_cast<uint8_t*>(&report),
      sizeof(report));
  consumerInputReport->notify();
}

void initializeBluetoothMouse() {
  Serial.println("Starting Bluetooth HID mouse...");

  BLEDevice::init(Settings::DEVICE_NAME);
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new MouseServerCallbacks());

  hidDevice = new BLEHIDDevice(server);
  hidDevice->manufacturer()->setValue("DIY Human-Friendly Air Mouse");
  hidDevice->pnp(0x02, 0x1234, 0x0005, 0x0100);
  hidDevice->hidInfo(0x00, 0x02);

  mouseInputReport = hidDevice->inputReport(Settings::MOUSE_REPORT_ID);
  MouseReport initialMouseReport = {0, 0, 0, 0};
  mouseInputReport->setValue(
      reinterpret_cast<uint8_t*>(&initialMouseReport),
      sizeof(initialMouseReport));

  keyboardInputReport = hidDevice->inputReport(Settings::KEYBOARD_REPORT_ID);
  KeyboardReport initialKeyboardReport = {0, 0, {0, 0, 0, 0, 0, 0}};
  keyboardInputReport->setValue(
      reinterpret_cast<uint8_t*>(&initialKeyboardReport),
      sizeof(initialKeyboardReport));

  consumerInputReport = hidDevice->inputReport(Settings::CONSUMER_REPORT_ID);
  ConsumerReport initialConsumerReport = {0};
  consumerInputReport->setValue(
      reinterpret_cast<uint8_t*>(&initialConsumerReport),
      sizeof(initialConsumerReport));

  hidDevice->reportMap(
      const_cast<uint8_t*>(HID_REPORT_MAP),
      sizeof(HID_REPORT_MAP));
  hidDevice->startServices();
  hidDevice->setBatteryLevel(100);

  BLESecurity* security = new BLESecurity();
  security->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_BOND);
  security->setCapability(ESP_IO_CAP_NONE);
  security->setKeySize(16);
  security->setInitEncryptionKey(
      ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  security->setRespEncryptionKey(
      ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);

  BLEAdvertising* advertising = BLEDevice::getAdvertising();

  BLEAdvertisementData advertisementData;
  advertisementData.setFlags(
      ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT);
  advertisementData.setAppearance(HID_MOUSE);
  advertisementData.setCompleteServices(hidDevice->hidService()->getUUID());

  BLEAdvertisementData scanResponseData;
  scanResponseData.setName(Settings::DEVICE_NAME);

  advertising->setAdvertisementData(advertisementData);
  advertising->setScanResponseData(scanResponseData);
  advertising->setScanResponse(true);
  advertising->setMinInterval(0x20);
  advertising->setMaxInterval(0x40);
  advertising->setMinPreferred(0x06);
  advertising->setMaxPreferred(0x12);
  advertising->start();

  Serial.print("Bluetooth advertising: ");
  Serial.println(Settings::DEVICE_NAME);
}

// ============================================================================
// تبادل الحركة بين النواتين بدون Queue متراكمة
// Core 1 يجمع الحركة، وCore 0 يسحبها ويرسل أحدث تقرير HID.
// ============================================================================

void clearMotionMailbox() {
  portENTER_CRITICAL(&motionMailboxMux);
  motionMailbox.deltaX = 0.0f;
  motionMailbox.deltaY = 0.0f;
  motionMailbox.resetRemainder = true;
  portEXIT_CRITICAL(&motionMailboxMux);
}

void publishMotionDelta(float deltaX, float deltaY, bool resetRemainder) {
  portENTER_CRITICAL(&motionMailboxMux);
  motionMailbox.deltaX += deltaX;
  motionMailbox.deltaY += deltaY;
  motionMailbox.resetRemainder =
      motionMailbox.resetRemainder || resetRemainder;
  portEXIT_CRITICAL(&motionMailboxMux);
}

MotionMailbox takeMotionMailbox() {
  MotionMailbox snapshot;

  portENTER_CRITICAL(&motionMailboxMux);
  snapshot = motionMailbox;
  motionMailbox.deltaX = 0.0f;
  motionMailbox.deltaY = 0.0f;
  motionMailbox.resetRemainder = false;
  portEXIT_CRITICAL(&motionMailboxMux);

  return snapshot;
}

// ============================================================================
// دوال رياضية خفيفة
// ============================================================================

float selectAxis(const Vec3& value, AxisSource source) {
  switch (source) {
    case AxisSource::X: return value.x;
    case AxisSource::Y: return value.y;
    case AxisSource::Z: return value.z;
  }
  return 0.0f;
}

Vec3 applyMountingMap(const Vec3& raw) {
  return {
    Settings::MOUNT_X_SIGN * selectAxis(raw, Settings::MOUNT_X_SOURCE),
    Settings::MOUNT_Y_SIGN * selectAxis(raw, Settings::MOUNT_Y_SOURCE),
    Settings::MOUNT_Z_SIGN * selectAxis(raw, Settings::MOUNT_Z_SOURCE)
  };
}

Vec2 add2(const Vec2& a, const Vec2& b) {
  return {a.x + b.x, a.y + b.y};
}

Vec2 scale2(const Vec2& value, float scale) {
  return {value.x * scale, value.y * scale};
}

float dot2(const Vec2& a, const Vec2& b) {
  return a.x * b.x + a.y * b.y;
}

float magnitude2(const Vec2& value) {
  return sqrtf(value.x * value.x + value.y * value.y);
}

Vec3 add3(const Vec3& a, const Vec3& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 subtract3(const Vec3& a, const Vec3& b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 scale3(const Vec3& value, float scale) {
  return {value.x * scale, value.y * scale, value.z * scale};
}

float dot3(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross3(const Vec3& a, const Vec3& b) {
  return {
    a.y * b.z - a.z * b.y,
    a.z * b.x - a.x * b.z,
    a.x * b.y - a.y * b.x
  };
}

float magnitude3(const Vec3& value) {
  return sqrtf(value.x * value.x + value.y * value.y + value.z * value.z);
}

Vec3 normalize3(const Vec3& value) {
  const float magnitude = magnitude3(value);
  if (magnitude <= 1.0e-7f) {
    return {0.0f, 0.0f, 0.0f};
  }
  return scale3(value, 1.0f / magnitude);
}

float mix3(const Vec3& value, const Mixer3& mixer) {
  return value.x * mixer.x + value.y * mixer.y + value.z * mixer.z;
}

float smoothStep01(float value) {
  value = constrain(value, 0.0f, 1.0f);
  return value * value * (3.0f - 2.0f * value);
}

Vec2 radialDeadZone2(const Vec2& value, float deadZone) {
  const float magnitude = magnitude2(value);
  if (magnitude <= deadZone || magnitude <= 1.0e-7f) {
    return {0.0f, 0.0f};
  }

  const float scale = (magnitude - deadZone) / magnitude;
  return scale2(value, scale);
}

Vec3 radialDeadZone3(const Vec3& value, float deadZone) {
  const float magnitude = magnitude3(value);
  if (magnitude <= deadZone || magnitude <= 1.0e-7f) {
    return {0.0f, 0.0f, 0.0f};
  }

  const float scale = (magnitude - deadZone) / magnitude;
  return scale3(value, scale);
}

Vec2 applyRadialResponseCurve2(
    const Vec2& value,
    float fullScale,
    float baseGain,
    float extraGain) {

  const float magnitude = magnitude2(value);
  if (magnitude <= 1.0e-7f) {
    return {0.0f, 0.0f};
  }

  const float normalized = smoothStep01(magnitude / fullScale);
  const float gain = baseGain + extraGain * normalized;
  return scale2(value, gain);
}

Vec2 limitMagnitude2(const Vec2& value, float maximumMagnitude) {
  const float magnitude = magnitude2(value);
  if (magnitude <= maximumMagnitude || magnitude <= 1.0e-7f) {
    return value;
  }

  return scale2(value, maximumMagnitude / magnitude);
}

float timeConstantAlpha(float deltaTime, float timeConstant) {
  if (timeConstant <= 0.0f) {
    return 1.0f;
  }
  return constrain(deltaTime / (timeConstant + deltaTime), 0.0f, 1.0f);
}

uint32_t calculateDebugPeriodSamples(uint32_t sampleRateHz, uint32_t debugRateHz) {
  if (debugRateHz == 0) {
    return 0;
  }

  const uint32_t period = sampleRateHz / debugRateHz;
  return period > 0 ? period : 1;
}

// ============================================================================
// Quaternion: بدون sin/cos داخل الحلقة الرئيسية
// ============================================================================

Quaternion normalizeQuaternion(const Quaternion& q) {
  const float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (norm <= 1.0e-8f) {
    return {1.0f, 0.0f, 0.0f, 0.0f};
  }

  const float inverse = 1.0f / norm;
  return {q.w * inverse, q.x * inverse, q.y * inverse, q.z * inverse};
}

Quaternion conjugateQuaternion(const Quaternion& q) {
  return {q.w, -q.x, -q.y, -q.z};
}

Quaternion multiplyQuaternion(const Quaternion& a, const Quaternion& b) {
  return {
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
  };
}

Vec3 rotateVectorByQuaternion(const Quaternion& q, const Vec3& value) {
  const Vec3 qVector = {q.x, q.y, q.z};
  const Vec3 twiceCross = scale3(cross3(qVector, value), 2.0f);

  return add3(
      value,
      add3(
          scale3(twiceCross, q.w),
          cross3(qVector, twiceCross)));
}

Quaternion quaternionFromTwoVectors(const Vec3& fromVector, const Vec3& toVector) {
  const Vec3 from = normalize3(fromVector);
  const Vec3 to = normalize3(toVector);
  const float dot = constrain(dot3(from, to), -1.0f, 1.0f);

  if (dot < -0.9999f) {
    Vec3 axis = cross3({1.0f, 0.0f, 0.0f}, from);
    if (magnitude3(axis) < 0.01f) {
      axis = cross3({0.0f, 1.0f, 0.0f}, from);
    }
    axis = normalize3(axis);
    return {0.0f, axis.x, axis.y, axis.z};
  }

  const Vec3 cross = cross3(from, to);
  return normalizeQuaternion({1.0f + dot, cross.x, cross.y, cross.z});
}

Quaternion relativeOrientation() {
  return multiplyQuaternion(
      conjugateQuaternion(state.referenceOrientation),
      state.orientation);
}

// ============================================================================
// 1€ Filter
// ============================================================================

float oneEuroSmoothingAlpha(float cutoffHz, float deltaTime) {
  cutoffHz = max(cutoffHz, 0.001f);
  const float timeConstant = 1.0f / (2.0f * PI * cutoffHz);
  return 1.0f / (1.0f + timeConstant / deltaTime);
}

float filterOneEuroAxis(
    OneEuroAxisState& filter,
    float input,
    float deltaTime,
    float minimumCutoffHz,
    float beta,
    float derivativeCutoffHz) {

  if (!filter.initialized) {
    filter.initialized = true;
    filter.previousRaw = input;
    filter.filteredValue = input;
    filter.filteredDerivative = 0.0f;
    return input;
  }

  const float derivative = (input - filter.previousRaw) / deltaTime;
  filter.previousRaw = input;

  const float derivativeAlpha =
      oneEuroSmoothingAlpha(derivativeCutoffHz, deltaTime);

  filter.filteredDerivative += derivativeAlpha *
      (derivative - filter.filteredDerivative);

  const float cutoffHz =
      minimumCutoffHz + beta * fabsf(filter.filteredDerivative);

  const float valueAlpha = oneEuroSmoothingAlpha(cutoffHz, deltaTime);
  filter.filteredValue += valueAlpha * (input - filter.filteredValue);

  return filter.filteredValue;
}

Vec3 filterOneEuroVec3(
    OneEuroVec3State& filter,
    const Vec3& input,
    float deltaTime,
    float minimumCutoffHz,
    float beta,
    float derivativeCutoffHz) {

  return {
    filterOneEuroAxis(
        filter.x, input.x, deltaTime,
        minimumCutoffHz, beta, derivativeCutoffHz),
    filterOneEuroAxis(
        filter.y, input.y, deltaTime,
        minimumCutoffHz, beta, derivativeCutoffHz),
    filterOneEuroAxis(
        filter.z, input.z, deltaTime,
        minimumCutoffHz, beta, derivativeCutoffHz)
  };
}

void resetOneEuroFilter(OneEuroVec3State& filter) {
  filter = OneEuroVec3State{};
}

// ============================================================================
// I2C / MPU6050-MPU6500-MPU9250
// ============================================================================

bool probeI2CAddress(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission(true) == 0;
}

bool writeMpuRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(state.mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

bool readMpuRegisters(uint8_t startRegister, uint8_t* destination, size_t length) {
  Wire.beginTransmission(state.mpuAddress);
  Wire.write(startRegister);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t received = Wire.requestFrom(
      state.mpuAddress,
      static_cast<uint8_t>(length),
      true);

  if (received != length) {
    return false;
  }

  for (size_t i = 0; i < length; ++i) {
    if (!Wire.available()) {
      return false;
    }
    destination[i] = Wire.read();
  }

  return true;
}

bool readMpuRegister(uint8_t reg, uint8_t& value) {
  return readMpuRegisters(reg, &value, 1);
}

int16_t combineBytes(uint8_t highByte, uint8_t lowByte) {
  return static_cast<int16_t>(
      (static_cast<uint16_t>(highByte) << 8) | lowByte);
}

bool readRawMpu(Vec3& rawAccelCounts, Vec3& rawGyroCounts) {
  uint8_t data[14];

  if (!readMpuRegisters(
          Settings::REG_ACCEL_XOUT_H,
          data,
          sizeof(data))) {
    return false;
  }

  rawAccelCounts = {
    static_cast<float>(combineBytes(data[0], data[1])),
    static_cast<float>(combineBytes(data[2], data[3])),
    static_cast<float>(combineBytes(data[4], data[5]))
  };

  rawGyroCounts = {
    static_cast<float>(combineBytes(data[8], data[9])),
    static_cast<float>(combineBytes(data[10], data[11])),
    static_cast<float>(combineBytes(data[12], data[13]))
  };

  return true;
}

bool readImuSample(ImuSample& sample) {
  Vec3 rawAccelCounts;
  Vec3 rawGyroCounts;

  if (!readRawMpu(rawAccelCounts, rawGyroCounts)) {
    return false;
  }

  const Vec3 rawAccelG = {
    rawAccelCounts.x / Settings::ACCEL_LSB_PER_G,
    rawAccelCounts.y / Settings::ACCEL_LSB_PER_G,
    rawAccelCounts.z / Settings::ACCEL_LSB_PER_G
  };

  const Vec3 rawGyroDps = {
    rawGyroCounts.x / Settings::GYRO_LSB_PER_DPS - state.rawGyroOffsetDps.x,
    rawGyroCounts.y / Settings::GYRO_LSB_PER_DPS - state.rawGyroOffsetDps.y,
    rawGyroCounts.z / Settings::GYRO_LSB_PER_DPS - state.rawGyroOffsetDps.z
  };

  sample.accelMeasuredG = applyMountingMap(rawAccelG);
  sample.gyroDps = applyMountingMap(rawGyroDps);

  sample.accelMeasuredG.x -= Settings::ACCEL_BIAS_G.x;
  sample.accelMeasuredG.y -= Settings::ACCEL_BIAS_G.y;
  sample.accelMeasuredG.z -= Settings::ACCEL_BIAS_G.z;

  sample.accelCorrectedG = subtract3(
      sample.accelMeasuredG,
      state.accelAutoBiasBodyG);

  sample.gyroDps = subtract3(
      sample.gyroDps,
      state.gyroAutoTrimDps);

  return true;
}

const char* imuName(uint8_t whoAmI) {
  switch (whoAmI) {
    case 0x68: return "MPU6050";
    case 0x70: return "MPU6500";
    case 0x71: return "MPU9250";
    case 0x73: return "MPU9255";
    default:   return "MPU-compatible/unknown";
  }
}

bool initializeImu() {
  if (probeI2CAddress(Settings::MPU_ADDRESS_1)) {
    state.mpuAddress = Settings::MPU_ADDRESS_1;
  } else if (probeI2CAddress(Settings::MPU_ADDRESS_2)) {
    state.mpuAddress = Settings::MPU_ADDRESS_2;
  } else {
    Serial.println("IMU not found at 0x68 or 0x69");
    return false;
  }

  Serial.printf("IMU found at 0x%02X\n", state.mpuAddress);

  if (!writeMpuRegister(Settings::REG_PWR_MGMT_1, 0x80)) {
    return false;
  }
  delay(100);

  if (!writeMpuRegister(Settings::REG_PWR_MGMT_1, 0x01)) {
    return false;
  }

  writeMpuRegister(Settings::REG_PWR_MGMT_2, 0x00);
  writeMpuRegister(Settings::REG_CONFIG, Settings::MPU_DLPF_CFG);
  writeMpuRegister(Settings::REG_SMPLRT_DIV, Settings::MPU_SAMPLE_DIVIDER);
  writeMpuRegister(
      Settings::REG_GYRO_CONFIG,
      static_cast<uint8_t>(Settings::GYRO_FS_SEL << 3));
  writeMpuRegister(
      Settings::REG_ACCEL_CONFIG,
      static_cast<uint8_t>(Settings::ACCEL_FS_SEL << 3));

  delay(60);

  if (!readMpuRegister(Settings::REG_WHO_AM_I, state.whoAmI)) {
    Serial.println("Could not read WHO_AM_I");
    return false;
  }

  // MPU6500/9250 يملك فلتر تسارع مستقلاً في ACCEL_CONFIG2.
  if (state.whoAmI != 0x68) {
    writeMpuRegister(Settings::REG_ACCEL_CONFIG2, Settings::MPU_DLPF_CFG);
  }

  Serial.printf(
      "WHO_AM_I=0x%02X (%s) | Gyro=+-500dps Accel=+-4g DLPF=%u Rate=%uHz\n",
      state.whoAmI,
      imuName(state.whoAmI),
      Settings::MPU_DLPF_CFG,
      Settings::SAMPLE_RATE_HZ);

  return true;
}

// ============================================================================
// معايرة الجايرو وتهيئة المرجع
// ============================================================================

bool calibrateGyroscope() {
  double meanX = 0.0;
  double meanY = 0.0;
  double meanZ = 0.0;
  double m2X = 0.0;
  double m2Y = 0.0;
  double m2Z = 0.0;
  uint16_t validSamples = 0;

  state.rawGyroOffsetDps = {0.0f, 0.0f, 0.0f};

  Serial.println("\nCalibrating gyro: keep the sensor completely still...");

  for (uint16_t i = 0; i < Settings::GYRO_CALIBRATION_SAMPLES; ++i) {
    Vec3 rawAccelCounts;
    Vec3 rawGyroCounts;

    if (readRawMpu(rawAccelCounts, rawGyroCounts)) {
      const double x = rawGyroCounts.x / Settings::GYRO_LSB_PER_DPS;
      const double y = rawGyroCounts.y / Settings::GYRO_LSB_PER_DPS;
      const double z = rawGyroCounts.z / Settings::GYRO_LSB_PER_DPS;

      ++validSamples;

      const double deltaX = x - meanX;
      meanX += deltaX / validSamples;
      m2X += deltaX * (x - meanX);

      const double deltaY = y - meanY;
      meanY += deltaY / validSamples;
      m2Y += deltaY * (y - meanY);

      const double deltaZ = z - meanZ;
      meanZ += deltaZ / validSamples;
      m2Z += deltaZ * (z - meanZ);
    }

    delay(Settings::SAMPLE_PERIOD_MS);
  }

  if (validSamples < Settings::GYRO_CALIBRATION_SAMPLES / 2) {
    Serial.println("Gyroscope calibration failed: not enough samples");
    return false;
  }

  const double denominator = validSamples > 1 ? validSamples - 1 : 1;
  const float stdX = static_cast<float>(sqrt(m2X / denominator));
  const float stdY = static_cast<float>(sqrt(m2Y / denominator));
  const float stdZ = static_cast<float>(sqrt(m2Z / denominator));
  const float maximumStd = max(stdX, max(stdY, stdZ));

  if (maximumStd > Settings::MAX_GYRO_CALIBRATION_STDDEV_DPS) {
    Serial.printf(
        "Calibration rejected: sensor moved (std %.3f/%.3f/%.3f dps)\n",
        stdX, stdY, stdZ);
    return false;
  }

  state.rawGyroOffsetDps = {
    static_cast<float>(meanX),
    static_cast<float>(meanY),
    static_cast<float>(meanZ)
  };

  Serial.printf(
      "Raw gyro offsets: X=%.4f Y=%.4f Z=%.4f dps | std=%.3f/%.3f/%.3f\n",
      state.rawGyroOffsetDps.x,
      state.rawGyroOffsetDps.y,
      state.rawGyroOffsetDps.z,
      stdX, stdY, stdZ);

  return true;
}

void resetMotionRuntime() {
  state.gyroAutoTrimDps = {0.0f, 0.0f, 0.0f};
  state.translationVelocityGSeconds = {0.0f, 0.0f};
  state.filteredGyroBodyDps = {0.0f, 0.0f, 0.0f};
  state.filteredLinearAccelReferenceG = {0.0f, 0.0f, 0.0f};
  state.stillnessStartedAtMs = millis();
  state.stationary = false;
  state.consecutiveImuErrors = 0;

  resetOneEuroFilter(state.gyroFilter);
  resetOneEuroFilter(state.linearAccelFilter);
}

bool initializeReferenceFrame() {
  double totalAX = 0.0;
  double totalAY = 0.0;
  double totalAZ = 0.0;
  uint16_t validSamples = 0;

  state.accelAutoBiasBodyG = {0.0f, 0.0f, 0.0f};
  state.gyroAutoTrimDps = {0.0f, 0.0f, 0.0f};

  Serial.println("Initializing hand reference: hold the normal pointing pose...");

  for (uint16_t i = 0; i < Settings::ATTITUDE_INIT_SAMPLES; ++i) {
    ImuSample sample;
    if (readImuSample(sample)) {
      totalAX += sample.accelMeasuredG.x;
      totalAY += sample.accelMeasuredG.y;
      totalAZ += sample.accelMeasuredG.z;
      ++validSamples;
    }
    delay(Settings::SAMPLE_PERIOD_MS);
  }

  if (validSamples < Settings::ATTITUDE_INIT_SAMPLES / 2) {
    Serial.println("Reference initialization failed");
    return false;
  }

  const Vec3 averageMeasuredG = {
    static_cast<float>(totalAX / validSamples),
    static_cast<float>(totalAY / validSamples),
    static_cast<float>(totalAZ / validSamples)
  };

  const float averageMagnitude = magnitude3(averageMeasuredG);
  if (averageMagnitude < 0.70f || averageMagnitude > 1.30f) {
    Serial.printf(
        "Reference rejected: gravity magnitude %.3fg is invalid\n",
        averageMagnitude);
    return false;
  }

  // نستفيد من فرق المقدار عن 1g كبداية محافظة للانحياز، من دون ادعاء
  // القدرة على فصل كامل bias عن الميل من وضع واحد فقط.
  const Vec3 gravityDirection = normalize3(averageMeasuredG);
  state.accelAutoBiasBodyG = subtract3(averageMeasuredG, gravityDirection);

  state.accelAutoBiasBodyG.x = constrain(
      state.accelAutoBiasBodyG.x,
      -Settings::MAX_AUTO_ACCEL_BIAS_G,
      Settings::MAX_AUTO_ACCEL_BIAS_G);
  state.accelAutoBiasBodyG.y = constrain(
      state.accelAutoBiasBodyG.y,
      -Settings::MAX_AUTO_ACCEL_BIAS_G,
      Settings::MAX_AUTO_ACCEL_BIAS_G);
  state.accelAutoBiasBodyG.z = constrain(
      state.accelAutoBiasBodyG.z,
      -Settings::MAX_AUTO_ACCEL_BIAS_G,
      Settings::MAX_AUTO_ACCEL_BIAS_G);

  const Vec3 correctedGravity = subtract3(
      averageMeasuredG,
      state.accelAutoBiasBodyG);

  const Vec3 worldUp = {0.0f, 0.0f, 1.0f};
  state.orientation = quaternionFromTwoVectors(correctedGravity, worldUp);
  state.referenceOrientation = state.orientation;
  state.gravityInReferenceG = rotateVectorByQuaternion(
      conjugateQuaternion(state.referenceOrientation),
      worldUp);

  resetMotionRuntime();

  Serial.printf(
      "Reference ready | GravityRef=%+.3f/%+.3f/%+.3f | AccelBias=%+.4f/%+.4f/%+.4f\n",
      state.gravityInReferenceG.x,
      state.gravityInReferenceG.y,
      state.gravityInReferenceG.z,
      state.accelAutoBiasBodyG.x,
      state.accelAutoBiasBodyG.y,
      state.accelAutoBiasBodyG.z);

  return true;
}

// ============================================================================
// Fusion ووضعية الحساس
// ============================================================================

void updateOrientation(const ImuSample& sample, float deltaTime) {
  Vec3 gyroRadPerSecond = scale3(sample.gyroDps, DEG_TO_RAD);

  const float accelMagnitude = magnitude3(sample.accelCorrectedG);

  if (accelMagnitude >= Settings::ATTITUDE_ACCEL_VALID_MIN_G &&
      accelMagnitude <= Settings::ATTITUDE_ACCEL_VALID_MAX_G) {

    const Vec3 measuredGravityBody = normalize3(sample.accelCorrectedG);
    const Vec3 estimatedGravityBody = rotateVectorByQuaternion(
        conjugateQuaternion(state.orientation),
        {0.0f, 0.0f, 1.0f});

    // measured x estimated يعطي إشارة التصحيح الصحيحة لـbody->world quaternion.
    const Vec3 gravityError = cross3(
        measuredGravityBody,
        estimatedGravityBody);

    const float magnitudeError = fabsf(accelMagnitude - 1.0f);
    const float magnitudeConfidence = 1.0f - smoothStep01(
        magnitudeError / Settings::ATTITUDE_ACCEL_REJECT_DELTA_G);

    // لا يكفي فحص |a|≈1g: التسارع الأفقي قد يبقي المقدار قريباً من 1g
    // لكنه ليس جاذبية. نقارن القياس أيضاً بالجاذبية المتوقعة من الـQuaternion.
    const float apparentLinearMagnitude = magnitude3(
        subtract3(sample.accelCorrectedG, estimatedGravityBody));

    const float motionConfidence = 1.0f - smoothStep01(
        apparentLinearMagnitude / Settings::ATTITUDE_LINEAR_REJECT_G);

    // أثناء الحركة نُبقي تصحيحاً ضعيفاً كي لا تنقطع العودة البطيئة تماماً،
    // وأثناء السكون نستخدم الجاذبية بقوة لتثبيت Roll/Pitch.
    const float confidence = magnitudeConfidence *
        (state.stationary ? 1.0f : (0.10f + 0.90f * motionConfidence));

    const float proportionalGain =
        (state.stationary
             ? Settings::ATTITUDE_KP_STILL
             : Settings::ATTITUDE_KP_MOVING) * confidence;

    gyroRadPerSecond = add3(
        gyroRadPerSecond,
        scale3(gravityError, proportionalGain));
  }

  const Quaternion angularVelocity = {
    0.0f,
    gyroRadPerSecond.x,
    gyroRadPerSecond.y,
    gyroRadPerSecond.z
  };

  const Quaternion derivative = multiplyQuaternion(
      state.orientation,
      angularVelocity);

  state.orientation.w += 0.5f * derivative.w * deltaTime;
  state.orientation.x += 0.5f * derivative.x * deltaTime;
  state.orientation.y += 0.5f * derivative.y * deltaTime;
  state.orientation.z += 0.5f * derivative.z * deltaTime;
  state.orientation = normalizeQuaternion(state.orientation);
}

Vec3 calculateLinearAccelerationInReference(const ImuSample& sample) {
  const Quaternion relative = relativeOrientation();

  const Vec3 accelInReference = rotateVectorByQuaternion(
      relative,
      sample.accelCorrectedG);

  Vec3 linear = subtract3(
      accelInReference,
      state.gravityInReferenceG);

  linear.x = constrain(
      linear.x,
      -Settings::MAX_LINEAR_ACCEL_G,
      Settings::MAX_LINEAR_ACCEL_G);
  linear.y = constrain(
      linear.y,
      -Settings::MAX_LINEAR_ACCEL_G,
      Settings::MAX_LINEAR_ACCEL_G);
  linear.z = constrain(
      linear.z,
      -Settings::MAX_LINEAR_ACCEL_G,
      Settings::MAX_LINEAR_ACCEL_G);

  return linear;
}

Vec3 calculateGyroInReference(const Vec3& gyroBodyDps) {
  return rotateVectorByQuaternion(relativeOrientation(), gyroBodyDps);
}

void updateStillnessAndAutoZero(
    const ImuSample& sample,
    const Vec3& filteredGyroBodyDps,
    const Vec3& filteredLinearReferenceG,
    float deltaTime) {

  const float gyroMagnitudeDps = magnitude3(filteredGyroBodyDps);
  const float linearMagnitudeG = magnitude3(filteredLinearReferenceG);

  const bool stillCandidate =
      gyroMagnitudeDps <= Settings::STILL_GYRO_MAX_DPS &&
      linearMagnitudeG <= Settings::STILL_LINEAR_ACCEL_MAX_G;

  const uint32_t nowMs = millis();

  if (stillCandidate) {
    if (state.stillnessStartedAtMs == 0) {
      state.stillnessStartedAtMs = nowMs;
    }

    if (static_cast<uint32_t>(nowMs - state.stillnessStartedAtMs) >=
        Settings::STILLNESS_HOLD_MS) {
      state.stationary = true;
    }
  } else {
    state.stillnessStartedAtMs = 0;
    state.stationary = false;
  }

  if (!state.stationary) {
    return;
  }

  if (Settings::ENABLE_ACCEL_AUTO_ZERO) {
    const Vec3 predictedGravityBody = rotateVectorByQuaternion(
        conjugateQuaternion(state.orientation),
        {0.0f, 0.0f, 1.0f});

    const Vec3 targetBias = subtract3(
        sample.accelMeasuredG,
        predictedGravityBody);

    const float alpha = timeConstantAlpha(
        deltaTime,
        Settings::ACCEL_AUTO_ZERO_TIME_CONSTANT_S);

    state.accelAutoBiasBodyG.x += alpha *
        (targetBias.x - state.accelAutoBiasBodyG.x);
    state.accelAutoBiasBodyG.y += alpha *
        (targetBias.y - state.accelAutoBiasBodyG.y);
    state.accelAutoBiasBodyG.z += alpha *
        (targetBias.z - state.accelAutoBiasBodyG.z);

    state.accelAutoBiasBodyG.x = constrain(
        state.accelAutoBiasBodyG.x,
        -Settings::MAX_AUTO_ACCEL_BIAS_G,
        Settings::MAX_AUTO_ACCEL_BIAS_G);
    state.accelAutoBiasBodyG.y = constrain(
        state.accelAutoBiasBodyG.y,
        -Settings::MAX_AUTO_ACCEL_BIAS_G,
        Settings::MAX_AUTO_ACCEL_BIAS_G);
    state.accelAutoBiasBodyG.z = constrain(
        state.accelAutoBiasBodyG.z,
        -Settings::MAX_AUTO_ACCEL_BIAS_G,
        Settings::MAX_AUTO_ACCEL_BIAS_G);
  }

  if (Settings::ENABLE_GYRO_AUTO_ZERO) {
    const float alpha = timeConstantAlpha(
        deltaTime,
        Settings::GYRO_AUTO_ZERO_TIME_CONSTANT_S);

    state.gyroAutoTrimDps.x += alpha * sample.gyroDps.x;
    state.gyroAutoTrimDps.y += alpha * sample.gyroDps.y;
    state.gyroAutoTrimDps.z += alpha * sample.gyroDps.z;

    state.gyroAutoTrimDps.x = constrain(
        state.gyroAutoTrimDps.x,
        -Settings::MAX_AUTO_GYRO_TRIM_DPS,
        Settings::MAX_AUTO_GYRO_TRIM_DPS);
    state.gyroAutoTrimDps.y = constrain(
        state.gyroAutoTrimDps.y,
        -Settings::MAX_AUTO_GYRO_TRIM_DPS,
        Settings::MAX_AUTO_GYRO_TRIM_DPS);
    state.gyroAutoTrimDps.z = constrain(
        state.gyroAutoTrimDps.z,
        -Settings::MAX_AUTO_GYRO_TRIM_DPS,
        Settings::MAX_AUTO_GYRO_TRIM_DPS);
  }
}

// ============================================================================
// التحويل البشري 3D -> 2D
// ============================================================================

Vec2 calculateRotationCursorSpeed(const Vec3& gyroReferenceDps) {
  if (!Settings::ENABLE_ROTATION_MOVEMENT) {
    return {0.0f, 0.0f};
  }

  Vec2 mixed = {
    mix3(gyroReferenceDps, Settings::ROTATION_TO_MOUSE_X),
    mix3(gyroReferenceDps, Settings::ROTATION_TO_MOUSE_Y)
  };

  mixed = radialDeadZone2(mixed, Settings::ROTATION_DEAD_ZONE_DPS);
  mixed = applyRadialResponseCurve2(
      mixed,
      Settings::ROTATION_FULL_SPEED_DPS,
      Settings::ROTATION_BASE_GAIN,
      Settings::ROTATION_HIGH_SPEED_EXTRA_GAIN);

  return {
    mixed.x * Settings::ROTATION_PIXELS_PER_DEGREE_X,
    mixed.y * Settings::ROTATION_PIXELS_PER_DEGREE_Y
  };
}

Vec2 mapLinearAccelerationToMouse(const Vec3& linearReferenceG) {
  Vec2 mapped = {
    mix3(linearReferenceG, Settings::TRANSLATION_TO_MOUSE_X),
    mix3(linearReferenceG, Settings::TRANSLATION_TO_MOUSE_Y)
  };

  return radialDeadZone2(
      mapped,
      Settings::TRANSLATION_ACCEL_DEAD_ZONE_G);
}

Vec2 updateTranslationVelocity(const Vec2& mappedAccelerationG, float deltaTime) {
  if (!Settings::ENABLE_TRANSLATION_MOVEMENT) {
    state.translationVelocityGSeconds = {0.0f, 0.0f};
    return state.translationVelocityGSeconds;
  }

  const Vec2 previousVelocity = state.translationVelocityGSeconds;

  state.translationVelocityGSeconds.x += mappedAccelerationG.x * deltaTime;
  state.translationVelocityGSeconds.y += mappedAccelerationG.y * deltaTime;

  // عندما تنتهي فرملة الحركة قرب الصفر، لا نسمح بضربة عكسية صغيرة.
  if (dot2(previousVelocity, state.translationVelocityGSeconds) < 0.0f &&
      magnitude2(state.translationVelocityGSeconds) <=
          Settings::TRANSLATION_REBOUND_STOP_G_SECONDS) {
    state.translationVelocityGSeconds = {0.0f, 0.0f};
  }

  const float accelerationMagnitude = magnitude2(mappedAccelerationG);
  const float activity = smoothStep01(
      accelerationMagnitude / Settings::TRANSLATION_DRAG_FULL_ACTIVITY_G);

  const float drag =
      Settings::TRANSLATION_COAST_DRAG_PER_SECOND +
      (Settings::TRANSLATION_ACTIVE_DRAG_PER_SECOND -
       Settings::TRANSLATION_COAST_DRAG_PER_SECOND) * activity;

  // تقريب مستقر ورخيص لـexp(-drag*dt).
  const float dragScale = 1.0f / (1.0f + drag * deltaTime);
  state.translationVelocityGSeconds = scale2(
      state.translationVelocityGSeconds,
      dragScale);

  state.translationVelocityGSeconds = limitMagnitude2(
      state.translationVelocityGSeconds,
      Settings::TRANSLATION_MAX_VELOCITY_G_SECONDS);

  if (state.stationary) {
    state.translationVelocityGSeconds = {0.0f, 0.0f};
  } else if (accelerationMagnitude <= 1.0e-6f &&
             magnitude2(state.translationVelocityGSeconds) <=
                 Settings::TRANSLATION_MIN_VELOCITY_G_SECONDS) {
    state.translationVelocityGSeconds = {0.0f, 0.0f};
  }

  return state.translationVelocityGSeconds;
}

Vec2 calculateTranslationCursorSpeed(
    const Vec2& mappedAccelerationG,
    const Vec2& translationVelocityGSeconds) {

  if (!Settings::ENABLE_TRANSLATION_MOVEMENT) {
    return {0.0f, 0.0f};
  }

  Vec2 curvedVelocity = applyRadialResponseCurve2(
      translationVelocityGSeconds,
      Settings::TRANSLATION_FULL_SPEED_G_SECONDS,
      Settings::TRANSLATION_BASE_GAIN,
      Settings::TRANSLATION_HIGH_SPEED_EXTRA_GAIN);

  Vec2 speed = {
    curvedVelocity.x * Settings::TRANSLATION_PIXELS_PER_G_SECOND_X,
    curvedVelocity.y * Settings::TRANSLATION_PIXELS_PER_G_SECOND_Y
  };

  // Feed-forward فقط عندما يكون التسارع يدفع في اتجاه السرعة الحالية
  // أو عندما تبدأ الحركة من السكون. أثناء الفرملة لا نعكس المؤشر.
  Vec2 driveAcceleration = mappedAccelerationG;
  const float velocityMagnitude = magnitude2(translationVelocityGSeconds);

  if (velocityMagnitude > Settings::TRANSLATION_MIN_VELOCITY_G_SECONDS &&
      dot2(driveAcceleration, translationVelocityGSeconds) < 0.0f) {
    driveAcceleration = {0.0f, 0.0f};
  }

  speed.x += driveAcceleration.x *
      Settings::TRANSLATION_FEED_FORWARD_PPS_PER_G;
  speed.y += driveAcceleration.y *
      Settings::TRANSLATION_FEED_FORWARD_PPS_PER_G;

  return speed;
}

Vec2 fuseRotationAndTranslation(
    const Vec2& rotationSpeed,
    const Vec2& translationSpeed) {

  const float rotationMagnitude = magnitude2(rotationSpeed);
  const float translationMagnitude = magnitude2(translationSpeed);

  Vec2 protectedTranslation = translationSpeed;

  if (rotationMagnitude > 1.0f && translationMagnitude > 1.0f) {
    const float alignment = constrain(
        dot2(rotationSpeed, translationSpeed) /
            (rotationMagnitude * translationMagnitude),
        -1.0f,
        1.0f);

    // إذا تعارضا، غالباً السبب بقايا gravity removal أثناء دوران المعصم.
    // لذلك نحمي مسار الجايرو الذي أثبت أنه أفضل عندك.
    if (alignment < 0.0f) {
      const float translationScale =
          Settings::CONFLICT_TRANSLATION_MIN_SCALE +
          (1.0f - Settings::CONFLICT_TRANSLATION_MIN_SCALE) *
              (alignment + 1.0f);
      protectedTranslation = scale2(
          protectedTranslation,
          translationScale);
    }

    Vec2 combined = add2(rotationSpeed, protectedTranslation);

    if (alignment > 0.55f) {
      const float alignedGain = 1.0f +
          Settings::ALIGNED_MOTION_EXTRA_GAIN *
          smoothStep01((alignment - 0.55f) / 0.45f);
      combined = scale2(combined, alignedGain);
    }

    return combined;
  }

  return add2(rotationSpeed, protectedTranslation);
}

// ============================================================================
// الأزرار وحلقات اللمس وإعادة المعايرة
// ============================================================================

void configureButtonPins() {
  const uint32_t nowMs = millis();

  for (uint8_t i = 0; i < Settings::BUTTON_COUNT; ++i) {
    const int pin = Settings::BUTTON_PINS[i];
    if (pin < 0) {
      continue;
    }

    pinMode(pin, INPUT_PULLUP);

    const bool pressed = digitalRead(pin) == LOW;
    state.gloveButtons[i].stablePressed = pressed;
    state.gloveButtons[i].lastRawPressed = pressed;
    state.gloveButtons[i].rawChangedAtMs = nowMs;
  }
}

uint8_t readMouseButtons() {
  uint8_t buttons = 0;
  const uint32_t nowMs = millis();

  for (uint8_t i = 0; i < Settings::BUTTON_COUNT; ++i) {
    const int pin = Settings::BUTTON_PINS[i];
    if (pin < 0) {
      continue;
    }

    ButtonDebounce& button = state.gloveButtons[i];
    const bool rawPressed = digitalRead(pin) == LOW;

    if (rawPressed != button.lastRawPressed) {
      button.lastRawPressed = rawPressed;
      button.rawChangedAtMs = nowMs;
    }

    if (rawPressed != button.stablePressed &&
        static_cast<uint32_t>(nowMs - button.rawChangedAtMs) >=
            Settings::BUTTON_DEBOUNCE_MS) {
      button.stablePressed = rawPressed;
    }

    if (button.stablePressed) {
      buttons |= Settings::BUTTON_MASKS[i];
    }
  }

  return buttons;
}

uint16_t readTouchMedian(uint8_t pin) {
  // ثلاث قراءات فقط: رفض قراءة شاذة مع إبقاء الحمل خفيفاً على Core 0 والـBLE.
  const uint16_t a = touchRead(pin);
  const uint16_t b = touchRead(pin);
  const uint16_t c = touchRead(pin);

  if (a > b) {
    if (b > c) return b;
    return a > c ? c : a;
  }

  if (a > c) return a;
  return b > c ? c : b;
}

void initializeTouchChannel(
    TouchChannelState& channel,
    uint8_t pin,
    float baseline,
    float manualPressDrop) {
  channel.pin = pin;
  channel.baseline = baseline;
  channel.filtered = baseline;

  // عتبة ثابتة ومجرّبة لكل حلقة، بدل الحساب التلقائي شديد الحساسية.
  channel.pressDrop = manualPressDrop;
  channel.releaseDrop = fmaxf(
      1.0f,
      channel.pressDrop * Settings::TOUCH_RELEASE_FRACTION);

  channel.enabled = baseline > 1.0f;
  channel.stableTouched = false;
  channel.lastRawTouched = false;
  channel.rawChangedAtMs = millis();
}

bool configureTouchControls() {
  Serial.println("Touch calibration starts shortly...");
  Serial.println("Do NOT touch GPIO13 / GPIO14 / D4 until calibration finishes.");
  delay(Settings::TOUCH_STARTUP_SETTLE_MS);

  double sumScrollUp = 0.0;
  double sumScrollDown = 0.0;
  double sumAction = 0.0;

  double sumSquaresScrollUp = 0.0;
  double sumSquaresScrollDown = 0.0;
  double sumSquaresAction = 0.0;

  for (uint16_t i = 0; i < Settings::TOUCH_CALIBRATION_SAMPLES; ++i) {
    const float up = static_cast<float>(
        readTouchMedian(Settings::TOUCH_SCROLL_UP_PIN));
    const float down = static_cast<float>(
        readTouchMedian(Settings::TOUCH_SCROLL_DOWN_PIN));
    const float action = static_cast<float>(
        readTouchMedian(Settings::TOUCH_ACTION_PIN));

    sumScrollUp += up;
    sumScrollDown += down;
    sumAction += action;

    sumSquaresScrollUp += up * up;
    sumSquaresScrollDown += down * down;
    sumSquaresAction += action * action;

    delay(Settings::TOUCH_CALIBRATION_SAMPLE_MS);
  }

  const float sampleCount =
      static_cast<float>(Settings::TOUCH_CALIBRATION_SAMPLES);

  const float baselineUp = static_cast<float>(sumScrollUp / sampleCount);
  const float baselineDown = static_cast<float>(sumScrollDown / sampleCount);
  const float baselineAction = static_cast<float>(sumAction / sampleCount);

  const float varianceUp = fmaxf(
      0.0f,
      static_cast<float>(sumSquaresScrollUp / sampleCount) -
          baselineUp * baselineUp);
  const float varianceDown = fmaxf(
      0.0f,
      static_cast<float>(sumSquaresScrollDown / sampleCount) -
          baselineDown * baselineDown);
  const float varianceAction = fmaxf(
      0.0f,
      static_cast<float>(sumSquaresAction / sampleCount) -
          baselineAction * baselineAction);

  const float noiseUp = sqrtf(varianceUp);
  const float noiseDown = sqrtf(varianceDown);
  const float noiseAction = sqrtf(varianceAction);

  initializeTouchChannel(
      touchState.scrollUp,
      Settings::TOUCH_SCROLL_UP_PIN,
      baselineUp,
      Settings::TOUCH_UP_PRESS_DROP);

  initializeTouchChannel(
      touchState.scrollDown,
      Settings::TOUCH_SCROLL_DOWN_PIN,
      baselineDown,
      Settings::TOUCH_DOWN_PRESS_DROP);

  initializeTouchChannel(
      touchState.action,
      Settings::TOUCH_ACTION_PIN,
      baselineAction,
      Settings::TOUCH_ACTION_PRESS_DROP);

  touchState.actionGesture = ActionTouchGestureState{};
  touchState.scrollUpGesture = ScrollTouchGestureState{};
  touchState.scrollDownGesture = ScrollTouchGestureState{};

  Serial.printf(
      "Touch UP: baseline=%.2f pressDrop=%.2f releaseDrop=%.2f noise=%.2f\n",
      touchState.scrollUp.baseline,
      touchState.scrollUp.pressDrop,
      touchState.scrollUp.releaseDrop,
      noiseUp);

  Serial.printf(
      "Touch DOWN: baseline=%.2f pressDrop=%.2f releaseDrop=%.2f noise=%.2f\n",
      touchState.scrollDown.baseline,
      touchState.scrollDown.pressDrop,
      touchState.scrollDown.releaseDrop,
      noiseDown);

  Serial.printf(
      "Touch ACTION: baseline=%.2f pressDrop=%.2f releaseDrop=%.2f noise=%.2f\n",
      touchState.action.baseline,
      touchState.action.pressDrop,
      touchState.action.releaseDrop,
      noiseAction);

  const bool ready = touchState.scrollUp.enabled &&
      touchState.scrollDown.enabled &&
      touchState.action.enabled;

  if (!ready) {
    Serial.println("Warning: one or more touch channels returned an invalid value");
  } else {
    Serial.println("Touch calibration finished: tested manual thresholds enabled.");
  }

  return ready;
}

void updateTouchChannel(TouchChannelState& channel, uint32_t nowMs) {
  if (!channel.enabled) {
    channel.stableTouched = false;
    return;
  }

  const float raw = static_cast<float>(readTouchMedian(channel.pin));
  channel.filtered += Settings::TOUCH_FILTER_ALPHA *
      (raw - channel.filtered);

  // في ESP32 الكلاسيكية تنخفض قراءة touchRead عند اللمس.
  const float capacitiveDrop = channel.baseline - channel.filtered;
  const float requiredDrop = channel.stableTouched
      ? channel.releaseDrop
      : channel.pressDrop;

  const bool rawTouched = capacitiveDrop >= requiredDrop;

  if (rawTouched != channel.lastRawTouched) {
    channel.lastRawTouched = rawTouched;
    channel.rawChangedAtMs = nowMs;
  }

  if (rawTouched != channel.stableTouched &&
      static_cast<uint32_t>(nowMs - channel.rawChangedAtMs) >=
          Settings::TOUCH_DEBOUNCE_MS) {
    channel.stableTouched = rawTouched;
  }

  // نتبع تغيّر الرطوبة والوضع ببطء شديد فقط عندما لا توجد لمسة.
  if (!channel.stableTouched && !rawTouched &&
      capacitiveDrop < channel.releaseDrop) {
    channel.baseline += Settings::TOUCH_BASELINE_ALPHA *
        (channel.filtered - channel.baseline);
  }
}

void resetTouchGestureRuntime() {
  touchState.actionGesture = ActionTouchGestureState{};
  touchState.scrollUpGesture = ScrollTouchGestureState{};
  touchState.scrollDownGesture = ScrollTouchGestureState{};

  touchState.actionGesture.previousTouched =
      touchState.action.stableTouched;
  touchState.scrollUpGesture.previousTouched =
      touchState.scrollUp.stableTouched;
  touchState.scrollDownGesture.previousTouched =
      touchState.scrollDown.stableTouched;
}

ActionTouchEvent updateActionTouchGesture(uint32_t nowMs) {
  ActionTouchGestureState& gesture = touchState.actionGesture;
  const bool touched = touchState.action.stableTouched;
  ActionTouchEvent event = ActionTouchEvent::None;

  if (touched && !gesture.previousTouched) {
    gesture.pressedAtMs = nowMs;
    gesture.holdTriggered = false;
  }

  // ننفذ الأمر عند رفع الإصبع. اللمسة القصيرة لا تنتظر نافذة Double Tap،
  // لذلك تصبح استجابة Enter أسرع بكثير.
  if (!touched && gesture.previousTouched) {
    const uint32_t pressDuration = nowMs - gesture.pressedAtMs;

    if (pressDuration < Settings::ACTION_BACK_HOLD_MS) {
      event = ActionTouchEvent::SelectFocused;
    } else if (pressDuration < Settings::ACTION_MENU_HOLD_MS) {
      event = ActionTouchEvent::Back;
    } else {
      event = ActionTouchEvent::Options;
    }
  }

  gesture.previousTouched = touched;
  return event;
}

uint8_t updateFocusFromMotion(
    const MotionMailbox& motion,
    float& focusAccumX,
    float& focusAccumY,
    uint32_t nowMs,
    uint32_t& nextFocusAllowedAtMs) {

  if (!Settings::ENABLE_MOTION_FOCUS) {
    focusAccumX = 0.0f;
    focusAccumY = 0.0f;
    return 0;
  }

  if (motion.resetRemainder) {
    focusAccumX = 0.0f;
    focusAccumY = 0.0f;
    return 0;
  }

  focusAccumX += motion.deltaX;
  focusAccumY += motion.deltaY;

  focusAccumX = fmaxf(-Settings::FOCUS_ACCUM_LIMIT,
                     fminf(Settings::FOCUS_ACCUM_LIMIT, focusAccumX));
  focusAccumY = fmaxf(-Settings::FOCUS_ACCUM_LIMIT,
                     fminf(Settings::FOCUS_ACCUM_LIMIT, focusAccumY));

  // عندما تتوقف اليد، نمسح الحركة الصغيرة المتراكمة كي لا يظهر سهم متأخر.
  if (fabsf(motion.deltaX) < Settings::FOCUS_IDLE_DELTA &&
      fabsf(motion.deltaY) < Settings::FOCUS_IDLE_DELTA) {
    focusAccumX *= Settings::FOCUS_IDLE_DECAY;
    focusAccumY *= Settings::FOCUS_IDLE_DECAY;
  }

  if (static_cast<int32_t>(nowMs - nextFocusAllowedAtMs) < 0) {
    return 0;
  }

  const float absX = fabsf(focusAccumX);
  const float absY = fabsf(focusAccumY);
  uint8_t keycode = 0;

  if (absX >= Settings::FOCUS_TRIGGER_X &&
      absX >= absY * Settings::FOCUS_AXIS_DOMINANCE) {
    keycode = focusAccumX > 0.0f
        ? Settings::KEYBOARD_ARROW_RIGHT
        : Settings::KEYBOARD_ARROW_LEFT;
  } else if (absY >= Settings::FOCUS_TRIGGER_Y &&
             absY >= absX * Settings::FOCUS_AXIS_DOMINANCE) {
    keycode = focusAccumY > 0.0f
        ? Settings::KEYBOARD_ARROW_DOWN
        : Settings::KEYBOARD_ARROW_UP;
  }

  if (keycode != 0) {
    focusAccumX = 0.0f;
    focusAccumY = 0.0f;
    nextFocusAllowedAtMs = nowMs + Settings::FOCUS_STEP_COOLDOWN_MS;
  }

  return keycode;
}

uint8_t updateOneNavigationTouch(
    const TouchChannelState& channel,
    ScrollTouchGestureState& gesture,
    bool otherTouched,
    uint8_t keycode,
    uint32_t nowMs) {

  (void)nowMs;  // لا يوجد تكرار زمني في هذه النسخة.

  const bool touched = channel.stableTouched;
  uint8_t outputKeycode = 0;

  // لمس الحلقتين معاً لا يرسل أمراً متعارضاً.
  if (otherTouched) {
    gesture.previousTouched = touched;
    return 0;
  }

  // نرسل السهم مرة واحدة فقط عند انتقال الحالة من غير ملامس إلى ملامس.
  // لن يُرسل مرة ثانية حتى يرفع المستخدم إصبعه بالكامل ثم يلمس من جديد.
  if (touched && !gesture.previousTouched) {
    outputKeycode = keycode;
  }

  gesture.previousTouched = touched;
  return outputKeycode;
}

uint8_t updateNavigationTouchControls(uint32_t nowMs) {
  const bool upTouched = touchState.scrollUp.stableTouched;
  const bool downTouched = touchState.scrollDown.stableTouched;

  const uint8_t upKeycode = updateOneNavigationTouch(
      touchState.scrollUp,
      touchState.scrollUpGesture,
      downTouched,
      Settings::KEYBOARD_ARROW_UP,
      nowMs);

  const uint8_t downKeycode = updateOneNavigationTouch(
      touchState.scrollDown,
      touchState.scrollDownGesture,
      upTouched,
      Settings::KEYBOARD_ARROW_DOWN,
      nowMs);

  return upKeycode != 0 ? upKeycode : downKeycode;
}

void updateAllTouchChannels(uint32_t nowMs) {
  updateTouchChannel(touchState.scrollUp, nowMs);
  updateTouchChannel(touchState.scrollDown, nowMs);
  updateTouchChannel(touchState.action, nowMs);
}

void printTouchDebugIfDue(uint32_t nowMs) {
  if (Settings::TOUCH_DEBUG_PRINT_HZ == 0) {
    return;
  }

  static uint32_t nextPrintAtMs = 0;
  const uint32_t periodMs = 1000 / Settings::TOUCH_DEBUG_PRINT_HZ;

  if (static_cast<int32_t>(nowMs - nextPrintAtMs) < 0) {
    return;
  }

  nextPrintAtMs = nowMs + periodMs;

  Serial.printf(
      "TOUCH U=%5.1f/%5.1f[%d] D=%5.1f/%5.1f[%d] A=%5.1f/%5.1f[%d]\n",
      touchState.scrollUp.filtered,
      touchState.scrollUp.baseline,
      touchState.scrollUp.stableTouched ? 1 : 0,
      touchState.scrollDown.filtered,
      touchState.scrollDown.baseline,
      touchState.scrollDown.stableTouched ? 1 : 0,
      touchState.action.filtered,
      touchState.action.baseline,
      touchState.action.stableTouched ? 1 : 0);
}

bool performRecalibration() {
  state.sensorReady = false;
  state.releaseAllInputsRequested = true;
  clearMotionMailbox();
  setCalibrationStatusLed(false);

  state.accelAutoBiasBodyG = {0.0f, 0.0f, 0.0f};
  state.gyroAutoTrimDps = {0.0f, 0.0f, 0.0f};
  resetMotionRuntime();

  if (!calibrateGyroscope() || !initializeReferenceFrame()) {
    setCalibrationStatusLed(false);
    Serial.println("Recalibration failed; send C and try again while fully still");
    return false;
  }

  state.sensorReady = true;
  setCalibrationStatusLed(true);
  Serial.println("Recalibration completed - BLUE LED ON");
  return true;
}

// ============================================================================
// Core 1: قراءة الحساس ومعالجة الحركة فقط
// ============================================================================

void motionTask(void* parameter) {
  (void)parameter;

  const TickType_t requestedSamplePeriod =
      pdMS_TO_TICKS(Settings::SAMPLE_PERIOD_MS);
  const TickType_t samplePeriod =
      requestedSamplePeriod > 0 ? requestedSamplePeriod : 1;

  TickType_t lastWakeTime = xTaskGetTickCount();
  int64_t previousTimeUs = esp_timer_get_time();

  uint32_t printCounter = 0;
  float executionTimeEmaUs = 0.0f;

  Vec2 lastRotationSpeed = {0.0f, 0.0f};
  Vec2 lastTranslationSpeed = {0.0f, 0.0f};
  Vec2 lastCursorSpeed = {0.0f, 0.0f};

  const uint32_t debugPeriodSamples = calculateDebugPeriodSamples(
      Settings::SAMPLE_RATE_HZ,
      Settings::DEBUG_PRINT_HZ);

  while (true) {
    const int64_t cycleStartUs = esp_timer_get_time();

    if (state.recalibrateRequested) {
      state.recalibrateRequested = false;
      performRecalibration();
      previousTimeUs = esp_timer_get_time();
      lastWakeTime = xTaskGetTickCount();
    }

    const int64_t currentTimeUs = esp_timer_get_time();
    float deltaTime =
        static_cast<float>(currentTimeUs - previousTimeUs) / 1000000.0f;
    previousTimeUs = currentTimeUs;
    deltaTime = constrain(
        deltaTime,
        0.001f,
        Settings::MAX_DELTA_TIME_S);

    Vec2 cursorSpeed = {0.0f, 0.0f};
    Vec2 rotationSpeed = {0.0f, 0.0f};
    Vec2 translationSpeed = {0.0f, 0.0f};

    if (state.sensorReady) {
      ImuSample sample;

      if (readImuSample(sample)) {
        state.consecutiveImuErrors = 0;

        updateOrientation(sample, deltaTime);

        state.filteredGyroBodyDps = filterOneEuroVec3(
            state.gyroFilter,
            sample.gyroDps,
            deltaTime,
            Settings::GYRO_ONE_EURO_MIN_CUTOFF_HZ,
            Settings::GYRO_ONE_EURO_BETA,
            Settings::GYRO_ONE_EURO_D_CUTOFF_HZ);

        const Vec3 linearReferenceG =
            calculateLinearAccelerationInReference(sample);

        state.filteredLinearAccelReferenceG = filterOneEuroVec3(
            state.linearAccelFilter,
            linearReferenceG,
            deltaTime,
            Settings::ACCEL_ONE_EURO_MIN_CUTOFF_HZ,
            Settings::ACCEL_ONE_EURO_BETA,
            Settings::ACCEL_ONE_EURO_D_CUTOFF_HZ);

        updateStillnessAndAutoZero(
            sample,
            state.filteredGyroBodyDps,
            state.filteredLinearAccelReferenceG,
            deltaTime);

        if (state.stationary &&
            magnitude3(state.filteredLinearAccelReferenceG) <=
                Settings::STATIONARY_ZERO_G) {
          state.filteredLinearAccelReferenceG = {0.0f, 0.0f, 0.0f};
        }

        const Vec3 gyroReferenceDps = calculateGyroInReference(
            state.filteredGyroBodyDps);

        rotationSpeed = calculateRotationCursorSpeed(gyroReferenceDps);

        const Vec2 mappedAccelerationG = mapLinearAccelerationToMouse(
            state.filteredLinearAccelReferenceG);

        const Vec2 translationVelocity = updateTranslationVelocity(
            mappedAccelerationG,
            deltaTime);

        translationSpeed = calculateTranslationCursorSpeed(
            mappedAccelerationG,
            translationVelocity);

        cursorSpeed = fuseRotationAndTranslation(
            rotationSpeed,
            translationSpeed);

        cursorSpeed = limitMagnitude2(
            cursorSpeed,
            Settings::MAX_CURSOR_SPEED_PPS);
      } else {
        if (state.consecutiveImuErrors < 255) {
          ++state.consecutiveImuErrors;
        }

        if (state.consecutiveImuErrors ==
            Settings::MAX_CONSECUTIVE_IMU_ERRORS) {
          Serial.println("Warning: repeated IMU read errors");
        }
      }
    }

    if (Settings::SWAP_OUTPUT_AXES) {
      const float temporary = cursorSpeed.x;
      cursorSpeed.x = cursorSpeed.y;
      cursorSpeed.y = temporary;
    }

    cursorSpeed.x *= Settings::OUTPUT_X_DIRECTION;
    cursorSpeed.y *= Settings::OUTPUT_Y_DIRECTION;

    const bool resetRemainder =
        Settings::RESET_FRACTION_WHEN_STILL &&
        state.stationary &&
        fabsf(cursorSpeed.x) <= Settings::REMAINDER_RESET_SPEED_PPS &&
        fabsf(cursorSpeed.y) <= Settings::REMAINDER_RESET_SPEED_PPS;

    if (state.bluetoothConnected && state.sensorReady) {
      publishMotionDelta(
          cursorSpeed.x * deltaTime,
          cursorSpeed.y * deltaTime,
          resetRemainder);
    } else {
      clearMotionMailbox();
      state.translationVelocityGSeconds = {0.0f, 0.0f};
    }

    lastRotationSpeed = rotationSpeed;
    lastTranslationSpeed = translationSpeed;
    lastCursorSpeed = cursorSpeed;

    const float executionTimeUs = static_cast<float>(
        esp_timer_get_time() - cycleStartUs);
    executionTimeEmaUs += 0.05f * (executionTimeUs - executionTimeEmaUs);

    if (debugPeriodSamples > 0 && ++printCounter >= debugPeriodSamples) {
      printCounter = 0;

      Serial.printf(
          "BT=%s Out=%7.1f/%7.1f | Rot=%7.1f/%7.1f | Trans=%7.1f/%7.1f | "
          "LAref=%+.3f/%+.3f/%+.3f | V=%+.4f/%+.4f | Still=%s | "
          "MotionLoop=%.0fus Stack=%u\n",
          state.bluetoothConnected ? "connected" : "waiting",
          lastCursorSpeed.x,
          lastCursorSpeed.y,
          lastRotationSpeed.x,
          lastRotationSpeed.y,
          lastTranslationSpeed.x,
          lastTranslationSpeed.y,
          state.filteredLinearAccelReferenceG.x,
          state.filteredLinearAccelReferenceG.y,
          state.filteredLinearAccelReferenceG.z,
          state.translationVelocityGSeconds.x,
          state.translationVelocityGSeconds.y,
          state.stationary ? "yes" : "no",
          executionTimeEmaUs,
          static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    }

    vTaskDelayUntil(&lastWakeTime, samplePeriod);
  }
}

// ============================================================================
// Core 0: Touch + الأزرار + إرسال Mouse/Keyboard HID
// ============================================================================

void hidInputTask(void* parameter) {
  (void)parameter;

  const TickType_t requestedPeriod =
      pdMS_TO_TICKS(Settings::SAMPLE_PERIOD_MS);
  const TickType_t period = requestedPeriod > 0 ? requestedPeriod : 1;
  TickType_t lastWakeTime = xTaskGetTickCount();

  float remainderX = 0.0f;
  float remainderY = 0.0f;

  float focusAccumX = 0.0f;
  float focusAccumY = 0.0f;
  uint32_t nextFocusAllowedAtMs = 0;

  uint8_t previousSentButtons = readMouseButtons();
  bool previousConnectionState = false;

  uint8_t pendingMousePulseMask = 0;
  uint8_t activeMousePulseMask = 0;
  uint8_t mousePulseStage = 0; // 0=none, 1=held, 2=release
  uint32_t mousePulseReleaseAtMs = 0;

  uint8_t pendingKeyboardKeycode = 0;
  uint8_t activeKeyboardKeycode = 0;
  bool keyboardKeyHeld = false;
  uint32_t keyboardReleaseAtMs = 0;

  uint16_t pendingConsumerUsage = 0;
  uint16_t activeConsumerUsage = 0;
  bool consumerUsageHeld = false;
  uint32_t consumerReleaseAtMs = 0;

  while (true) {
    const uint32_t nowMs = millis();
    updateAllTouchChannels(nowMs);
    printTouchDebugIfDue(nowMs);

    uint8_t navigationKeycode = 0;

    if (state.sensorReady) {
      const ActionTouchEvent actionEvent = updateActionTouchGesture(nowMs);
      navigationKeycode = updateNavigationTouchControls(nowMs);

      // Up/Down يعملان مثل D-pad في الريموت، وليس Mouse Wheel.
      if (navigationKeycode != 0 && pendingKeyboardKeycode == 0) {
        pendingKeyboardKeycode = navigationKeycode;
      }

      switch (actionEvent) {
        case ActionTouchEvent::SelectFocused:
          Serial.println("Touch action: TAP -> ENTER / SELECT");
          // نعطي زر Select أولوية على سهم قد يكون بانتظار الإرسال.
          pendingKeyboardKeycode = Settings::KEYBOARD_ENTER;
          break;

        case ActionTouchEvent::Back:
          Serial.println("Touch action: MEDIUM HOLD -> ANDROID BACK (AC Back)");
          pendingConsumerUsage = Settings::CONSUMER_BACK_USAGE;
          break;

        case ActionTouchEvent::Options:
          Serial.println("Touch action: LONG HOLD -> ANDROID MENU/OPTIONS");
          pendingConsumerUsage = Settings::CONSUMER_MENU_USAGE;
          break;

        case ActionTouchEvent::None:
          break;
      }
    } else {
      resetTouchGestureRuntime();
      navigationKeycode = 0;
    }

    if (state.releaseAllInputsRequested) {
      state.releaseAllInputsRequested = false;
      remainderX = 0.0f;
      remainderY = 0.0f;
      focusAccumX = 0.0f;
      focusAccumY = 0.0f;
      nextFocusAllowedAtMs = nowMs;
      pendingMousePulseMask = 0;
      activeMousePulseMask = 0;
      mousePulseStage = 0;
      pendingKeyboardKeycode = 0;
      activeKeyboardKeycode = 0;
      keyboardKeyHeld = false;
      pendingConsumerUsage = 0;
      activeConsumerUsage = 0;
      consumerUsageHeld = false;
      resetTouchGestureRuntime();

      if (state.bluetoothConnected) {
        sendMouseReport(0, 0, 0, 0);
        sendKeyboardReport(0, 0);
        sendConsumerReport(0);
      }

      previousSentButtons = 0;
    }

    const MotionMailbox motion = takeMotionMailbox();
    if (motion.resetRemainder) {
      remainderX = 0.0f;
      remainderY = 0.0f;
    }

    const bool connected = state.bluetoothConnected;
    const uint8_t physicalButtons = readMouseButtons();

    if (connected && !previousConnectionState) {
      remainderX = 0.0f;
      remainderY = 0.0f;
      focusAccumX = 0.0f;
      focusAccumY = 0.0f;
      nextFocusAllowedAtMs = nowMs;
      previousSentButtons = static_cast<uint8_t>(~physicalButtons);
      resetTouchGestureRuntime();
    }

    if (!connected) {
      remainderX = 0.0f;
      remainderY = 0.0f;
      focusAccumX = 0.0f;
      focusAccumY = 0.0f;
      nextFocusAllowedAtMs = nowMs;
      pendingMousePulseMask = 0;
      activeMousePulseMask = 0;
      mousePulseStage = 0;
      pendingKeyboardKeycode = 0;
      activeKeyboardKeycode = 0;
      keyboardKeyHeld = false;
      pendingConsumerUsage = 0;
      activeConsumerUsage = 0;
      consumerUsageHeld = false;
      previousSentButtons = physicalButtons;
    } else {
      remainderX += motion.deltaX;
      remainderY += motion.deltaY;

      const int movementX = constrain(
          static_cast<int>(truncf(remainderX)),
          -127,
          127);
      const int movementY = constrain(
          static_cast<int>(truncf(remainderY)),
          -127,
          127);

      remainderX -= movementX;
      remainderY -= movementY;

      // حركة المؤشر نفسها تحرك Focus باتجاهها خطوة بخطوة. نعطي اللمس
      // والأوامر الحالية أولوية حتى لا تختلط نبضتان معاً.
      if (!keyboardKeyHeld && pendingKeyboardKeycode == 0) {
        const uint8_t motionFocusKey = updateFocusFromMotion(
            motion,
            focusAccumX,
            focusAccumY,
            nowMs,
            nextFocusAllowedAtMs);

        if (motionFocusKey != 0) {
          pendingKeyboardKeycode = motionFocusKey;
          Serial.printf("Motion focus -> keycode 0x%02X\n", motionFocusKey);
        }
      }

      if (mousePulseStage == 0 && pendingMousePulseMask != 0) {
        activeMousePulseMask = pendingMousePulseMask;
        pendingMousePulseMask = 0;
        mousePulseStage = 1;
        mousePulseReleaseAtMs =
            nowMs + Settings::MOUSE_PULSE_HOLD_MS;
      }

      const uint8_t syntheticButtons =
          mousePulseStage == 1 ? activeMousePulseMask : 0;
      const uint8_t finalButtons = physicalButtons | syntheticButtons;

      const bool buttonsChanged = finalButtons != previousSentButtons;
      const bool forceMouseReport = mousePulseStage != 0;

      if (Settings::ENABLE_POINTER_MOVEMENT &&
          (movementX != 0 || movementY != 0 ||
           buttonsChanged || forceMouseReport)) {
        sendMouseReport(
            static_cast<int8_t>(movementX),
            static_cast<int8_t>(movementY),
            finalButtons,
            0);
        previousSentButtons = finalButtons;
      }

      if (mousePulseStage == 1 &&
          static_cast<int32_t>(nowMs - mousePulseReleaseAtMs) >= 0) {
        mousePulseStage = 2;
      } else if (mousePulseStage == 2) {
        mousePulseStage = 0;
        activeMousePulseMask = 0;
      }

      if (!keyboardKeyHeld && pendingKeyboardKeycode != 0) {
        activeKeyboardKeycode = pendingKeyboardKeycode;
        pendingKeyboardKeycode = 0;
        sendKeyboardReport(activeKeyboardKeycode, 0);
        keyboardKeyHeld = true;
        keyboardReleaseAtMs =
            nowMs + Settings::KEYBOARD_PULSE_HOLD_MS;
      } else if (keyboardKeyHeld &&
                 static_cast<int32_t>(nowMs - keyboardReleaseAtMs) >= 0) {
        sendKeyboardReport(0, 0);
        keyboardKeyHeld = false;
        activeKeyboardKeycode = 0;
      }

      if (!consumerUsageHeld && pendingConsumerUsage != 0) {
        activeConsumerUsage = pendingConsumerUsage;
        pendingConsumerUsage = 0;
        sendConsumerReport(activeConsumerUsage);
        consumerUsageHeld = true;
        consumerReleaseAtMs =
            nowMs + Settings::CONSUMER_PULSE_HOLD_MS;
      } else if (consumerUsageHeld &&
                 static_cast<int32_t>(nowMs - consumerReleaseAtMs) >= 0) {
        sendConsumerReport(0);
        consumerUsageHeld = false;
        activeConsumerUsage = 0;
      }
    }

    previousConnectionState = connected;
    vTaskDelayUntil(&lastWakeTime, period);
  }
}

// ============================================================================
// setup / loop
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(800);

  // يبقى مطفأ طوال الإقلاع والمعايرة.
  setCalibrationStatusLed(false);

  Serial.println("\n================================================");
  Serial.println("ESP32 Human-Friendly 6DOF Air Mouse v2");
  Serial.println("Dual-core + Touch + Mouse/Keyboard/Consumer HID + Quaternion + 1Euro + ZUPT");
  Serial.println("================================================");

  configureButtonPins();
  configureTouchControls();
  initializeBluetoothMouse();

  Serial.println("\nStarting I2C...");

  if (!Wire.begin(
          Settings::SDA_PIN,
          Settings::SCL_PIN,
          Settings::I2C_FREQUENCY)) {
    Serial.println("I2C initialization failed");
    return;
  }

  Wire.setTimeOut(20);

  if (!initializeImu()) {
    Serial.println("\nCheck wiring:");
    Serial.println("VCC -> 3.3V");
    Serial.println("GND -> GND");
    Serial.printf("SDA -> GPIO %u\n", Settings::SDA_PIN);
    Serial.printf("SCL -> GPIO %u\n", Settings::SCL_PIN);
    return;
  }

  if (!calibrateGyroscope() || !initializeReferenceFrame()) {
    setCalibrationStatusLed(false);
    return;
  }

  state.sensorReady = true;
  setCalibrationStatusLed(true);

  const BaseType_t motionTaskResult = xTaskCreatePinnedToCore(
      motionTask,
      "air_mouse_motion",
      7168,
      nullptr,
      3,
      nullptr,
      1);

  const BaseType_t hidTaskResult = xTaskCreatePinnedToCore(
      hidInputTask,
      "air_mouse_hid_touch",
      5120,
      nullptr,
      2,
      nullptr,
      0);

  if (motionTaskResult != pdPASS || hidTaskResult != pdPASS) {
    state.sensorReady = false;
    setCalibrationStatusLed(false);
    Serial.println("Could not create one or more FreeRTOS tasks");
    return;
  }

  Serial.println("\nMouse ready - BLUE LED means calibration finished");
  Serial.println("Dual core: Core1=IMU/motion, Core0=Touch/buttons/HID");
  Serial.println("At calibration: keep the usual pointing pose, not an arbitrary pose.");
  Serial.println("Touch GPIO13=D-pad Up, GPIO14=D-pad Down");
  Serial.println("Touch D4/GPIO4: tap=Enter/Select, double tap=Android Back, hold=Android Menu/Options");
  Serial.println("Glove: index=left, middle=right, ring=middle, pinky=button4");
  Serial.println("Send C in Serial Monitor to recalibrate the neutral reference.");
}

void loop() {
  if (state.connectionMessagePending) {
    state.connectionMessagePending = false;
    Serial.println("\nBluetooth connected");
  }

  if (state.disconnectionMessagePending) {
    state.disconnectionMessagePending = false;
    Serial.println("\nBluetooth disconnected");
  }

  if (state.restartAdvertisingRequested) {
    state.restartAdvertisingRequested = false;
    delay(100);
    BLEDevice::startAdvertising();
    Serial.println("Bluetooth advertising restarted");
  }

  while (Serial.available()) {
    const char command = Serial.read();

    if ((command == 'c' || command == 'C') &&
        !state.recalibrateRequested) {
      Serial.println("\nKeep the normal pointing pose fully still...");
      state.recalibrateRequested = true;
    }
  }

  delay(20);
}
