#define ver F("160x19")
/*
   Для Карат-3,5
    "GyverOLED.h" и меню на русском языке
    Добавлено управление ДПФ
    Для версии плат синтезатора 150х12
   F2 = 13557.6kHz(LSB)-13560kHz(USB)
   F1 = 34440kHz
   F0 = VFO+F2+F1
   ВНИМАНИЕ!!! Применять ядро от AlexGyver: https://github.com/AlexGyver/GyverCore
   Добавлен Канальный режим. В нем недоступны "лишние" настройки
   Максимум 30 каналов.
   Включение с нажатым кнобом переводит в режим инжменю.
   Добавлен цифровой фильтр для вольтметра
   Тональник на D10
   Реализовано кольцевое хранение настроек в памяти, для уменьшения износа ячеек EEPROM
   Бекап и восстановление полностью копирует и восстанавливает все настройки всех каналов.
   Реализован прямой ключ и Ямбик манипулятор с настройкой 5-40WPM
   Телеграф выдаёт "1" на Q8 дешифратора 74HC595 в течении CW передачи. 
   CW передача работает в режиме SSB.
   CW посылки формируются на CLK1 выходе 5351 передачей Lo со сдвигом на величину тона CW.
   Так же реализованы режимы Ямбик A/B, реверс Dot/Dash и есть режим обучения, когда трансивер не переходит на CW передачу.

*/
#define SAVE_DELAY 5000UL
//#define SI_OVERCLOCK 750000000L
#define ENCODER_OPTIMIZE_INTERRUPTS

#define crcmod 7// поправка расчета CRC для НЕ СОВМЕСТИМОСТИ со старыми прошивками

//#define SCREEN_WIDTH 128 // OLED display width, in pixels
//#define SCREEN_HEIGHT 32 // OLED display height, in pixels
// Declaration for an SSD1306 display connected to I2C (SDA, SCL pins)
//#define OLED_RESET     -1 // Reset pin # (or -1 if sharing Arduino reset pin)
//#define OLED_I2C_ADRESS 0x3C // Display I2c adress

#define FullContrast 255
#define LowContrast 1
#define x00 66 //Положение начала полосок измерения прямой/обратной мощности

#define max_number_of_bands	30 // Максимальное количество диапазонов.
#define Si_Xtall_MinFreq 22000000UL // Минимальная Частота кварца si5351, Гц.
#define Si_Xtall_MaxFreq 35000000UL // Максимальная Частота кварца si5351, Гц.
#define si_cload SI5351_CRYSTAL_LOAD_10PF// 
#define lo_max_freq 13580000UL // Максимальная частота 13560 КГц опоры, Гц.
#define lo_min_freq 13540000UL // Минимальная частота 13560 КГц опоры, Гц.
#define bfo_max_freq 80000000UL // Максимальная частота F2 опоры, Гц.
#define bfo_min_freq 30000000UL // Минимальная частота F2 опоры, Гц.
#define min_hardware_freq 15 // *100KHz Минимальный железный предел частоты диапазона VFO
#define max_hardware_freq 300 // *100KHz Максимальный железный предел частоты диапазона VFO
#define ONE_WIRE_BUS 14 // Порт датчика температуры
#define myEncBtn 4 // Порт нажатия кноба.
#define fwdpin 15 // Порт fwd показометра мощности. А1
#define revpin 16 // Порт rew показометра мощности. А2
#define mybattpin 21 // Порт датчика АКБ
#define txsenspin 17 //Порт датчика ТХ
#define pttpin 6 // PTT.
#define dotpin 5 // CW TX dot.
#define dashpin 7 // CW TX dash.
#define txenpin 9 // TX en out pin.
#define rxenpin 8 // ATU-100 en out pin.
#define ANT_TUNE_SHIFT_HZ 1000UL // Сдвиг несущей при настройке антенны, Гц.
#define pttdelay 50 //Задержка выключения PTT.

#define CAT_BAUD 9600
#define CAT_RADIO_ADDRESS 0x94
#define CAT_PC_ADDRESS 0xE0
#define CAT_RX_BUFFER_SIZE 12
#define CAT_TX_BUFFER_SIZE 12
#define CAT_CHANGE_FREQ 0x01
#define CAT_CHANGE_MODE 0x02
#define CW_DEBOUNCE_COUNT 10 // Порог счётчика антидребезга CW.

// Битовые настройки CW в general_setting.cwtype.
#define CWT_PADDLE       0x01  // 0: BUG, 1: Paddle
#define CWT_IAMBIC_B     0x02  // 0: Iambic A, 1: Iambic B
#define CWT_REVERSE      0x04  // 0: Normal, 1: REV
#define CWT_TX_ENABLE    0x08  // 0: Обучение, 1: TX разрешён
#define CWT_VOLUME_MASK  0xF0  // Старшая тетрада: громкость самоконтроля 0–15

#define minEncSpeed 1000 // Минимальная скорость вращения энкодера.

// Пины управления ФНЧ передатчика
#define dataPin 11 // DS 74hc595 controller pin
#define latchPin 12 // ST_CP 74hc595 controller pin 
#define clockPin 13 //  SH_CP 74hc595 controller pin

// границы переключения ФНЧ или ДПФ


//#include "Adafruit_SSD1306.h" // Use version 1.2.7!!!
#include "src/si5351a.h"
#include "Wire.h"
#include "src/Encoder.h"
#include "src/Eeprom24C32_64.h"
#include "src/GyverDS18Single.h"
#include "src/DS1307RTC.h"
#include "src/GyverTimers.h"
#include "EEPROM.h"
#include "src/GyverOLED.h"
#include "src/MorseTable.h"

const static uint8_t icons_8x8[][8] PROGMEM = {
  {0x00, 0x44, 0x44, 0x5f, 0x44, 0x44, 0x00, 0x00}, // 0 - +- symbol
  {0x06, 0x0f, 0x09, 0x0f, 0x06, 0x00, 0x00, 0x00}, // 1 - DEGrees symbol
};

//Общие настройки
struct general_set {
  uint8_t stp = 3; //Начальный шаг настройки.
  uint8_t band = 0; // Стартовый диапазон.
  uint8_t number_of_bands = 0; // Количество диапазонов.
  bool cmode = false; // Канальный режим.
  uint32_t bfo_freq = 34430000UL; // Начальная частота BFO при первом включении.
  uint32_t lsb_lo_freq = 13558400UL; // Начальная частота опоры LSB при первом включении.
  uint32_t usb_lo_freq = 13561000UL; // Начальная частота опоры USB при первом включении.
  uint32_t Si_Xtall_Freq = 32000000UL; // Начальная частота кварца синтезатора, Гц.
  uint8_t batt_cal = 208; // Начальная калибровка вольтметра.
  bool reverse_encoder = false; //Реверс энкодера.
  uint8_t mem_enc_div = 6; // Делитель импульсов энкодера
  int8_t temp_cal = 0; //Калибровка термометра
  uint8_t b4 = 200; // Граница b4 переключения ФНЧ передатчика * 100кГц
  uint8_t b3 = 130; // Граница b3 переключения ФНЧ передатчика * 100кГц
  uint8_t b2 = 80; // Граница b2 переключения ФНЧ передатчика * 100кГц
  uint8_t b1 = 40; // Граница b1 переключения ФНЧ передатчика * 100кГц
  //CW Section
  uint8_t cwdelay = 50; // Задержка переключения на прием после CW передачи * 10мсек
  uint8_t cwtone = 70; // Сдвиг частоты CW *10 Гц
  uint8_t cwtype = 0x50; // Бит 0: BUG/Paddle; бит 1: Iambic A/B; бит 2: Normal/REV; бит 3: обучение/TX; биты 4–7: громкость самоконтроля 0–15 (заводское значение 5).
  bool PowerDoubler = 1; // ВКЛ-ВЫКЛ удвоителя питания.
  int32_t if_shift = 0; // Значение If-Shift.
  bool ALC_RX = 0; // ВКЛ-ВЫКЛ АРУ Приемника.
  uint8_t cwWPM = 20; // Скорость Paddle, слов в минуту
} general_setting;


// Диапазонные настройки
struct band_set {
  bool mode = 0; // LSB=0, USB=1.
  uint32_t vfo_freq = 7100000UL; // Начальная частота VFO при первом включении.
  uint32_t min_freq = 15UL; // *100KHz Минимальный предел частоты диапазона VFO.
  uint32_t max_freq = 300UL; // *100KHz Максимальный предел частоты диапазона VFO.
} band_setting;

// Размеры структур являются частью фиксированного формата AT24C32.
static_assert(sizeof(general_set) == 38, "general_set layout changed: update EEPROM map");
static_assert(sizeof(band_set) == 13, "band_set layout changed: update ring record format");

// Текущий рабочий диапазон. Поле general_setting.band оставлено в структуре для старого формата.
uint8_t band = 0;


//
//
//

uint8_t menu = 0; //Начальное положение меню.
uint16_t arraystp[] = {1, 10, 50, 100, 500, 1000, 10000}; //шаги настройки * 10 герц.

uint8_t enc_div = 4;
//uint8_t mypower = 0;
// float myswr=0;
uint16_t fwdpower = 0;
uint16_t revpower = 0;
uint8_t mybatt = 0;
int8_t temperature = 0;
uint16_t screenstep = 1000;
uint16_t rawbatt = 0;
bool antTuneActive = false;

long oldPosition  = 0;
bool actencf = false;
bool txen = false;
bool knobup = true;
bool exitmenu = false;
bool reqtemp = false;
bool timesetup = false;
bool actfmenuf = false;
//bool HiBand = false;

// Виртуальное состояние CW — не управляет аппаратурой.
bool cwVirtualActive = false;
bool cwVirtualKeyDown = false;

// Флаги аппаратного CW. Ими управляет только cwsequencer().
bool cwtxen = false;
bool cwkeydown = false;
bool cwsemitoneen = false;
bool morsePlaying = false; // Сейчас исполняется текстовая CW-посылка.
bool cwMenuExitPending = false; // Выход на главный экран после завершения CW_BREAK.

// Состояние текстовой посылки, обслуживаемой обычным cw() из loop().
enum : uint8_t {
  CW_TEXT_IDLE,
  CW_TEXT_START,
  CW_TEXT_KEY_DOWN,
  CW_TEXT_GAP,
  CW_TEXT_FINISH
};

enum CwCommand : uint8_t {
  CW_BREAK
};

struct CwTextState {
  const char *text;
  uint16_t charPos;
  uint8_t firstByte;
  uint8_t byteCount;
  uint8_t bytePos;
  uint8_t pattern;
  uint8_t elementCount;
  uint8_t elementPos;
  uint8_t phase;
  bool loadSymbol;
  bool loadByte;
  bool breakRequested;
  uint32_t elementStartedAt;
  uint32_t elementDurationMs;
  uint32_t nextAt;
};

static CwTextState cwText = {};

void cw();
void cw(const char *text);
void cw(CwCommand command);

uint32_t cwkeyreleasetimer = 0;
uint8_t cwkeycount = 0;


// PTT flags
bool ptten = 0;
bool pttdown = 0;
bool state = 0;
uint8_t pttcount = 0;
uint32_t pttreleasetimer = 0;

// CI-V state
bool catPttRequest = false;
uint8_t catChangeFlags = 0;
uint8_t catRxBuffer[CAT_RX_BUFFER_SIZE];
uint8_t catRxLength = 0;
uint8_t catTxBuffer[CAT_TX_BUFFER_SIZE];
uint8_t catTxLength = 0;




uint32_t previousdsp = 0;
uint32_t previoustemp = 0;
uint32_t previoustime = 0;
uint32_t knobMillis = 0;
uint32_t actenc = 0;

byte byteToSend = 0;
byte bpf_set = 0;

byte backup_index = 0;
byte restore_index = 0;

#define MEM_READ  0
#define MEM_WRITE 1
#define BAND_RING_COUNT (max_number_of_bands + 1)
#define BAND_RING_SIZE 128
#define BAND_RECORD_SIZE 15
#define BAND_LOG_RING_SIZE 88
#define BAND_LOG_RECORD_SIZE 3

// Единая карта двух ручных слотов полного Backup во внутренней EEPROM МК.
// Все смещения заданы относительно начала соответствующего слота.
namespace BackupMap {
enum : uint16_t {
  SlotSize = 510U,
  SlotCount = 2U,
  TotalSize = SlotSize * SlotCount,

  GeneralOffset = 0U,
  GeneralSize = sizeof(general_set),
  SelectedBandOffset = GeneralOffset + GeneralSize,
  RingDataOffset = SelectedBandOffset + 1U,
  RingRecordSize = BAND_RECORD_SIZE,
  RingCount = BAND_RING_COUNT,
  RingDataSize = RingCount * RingRecordSize,

  MetaOffset = RingDataOffset + RingDataSize,
  SignatureOffset = MetaOffset,
  VersionOffset = SignatureOffset + 1U,
  SlotNumberOffset = VersionOffset + 1U,
  CommitOffset = SlotNumberOffset + 1U,

  // CRC охватывает байты 0..506. Маркер CommitOffset в CRC не входит.
  CrcLength = CommitOffset,
  CrcOffset = CommitOffset + 1U,
  CrcSize = 2U,

  Signature = 0x4B,
  FormatVersion = 1U,
  CommitMarker = 0xA5
};
}

static_assert(BackupMap::GeneralSize == 38U, "Backup general settings layout has changed");
static_assert(BackupMap::RingRecordSize == 15U, "Backup band record size has changed");
static_assert(BackupMap::RingCount == 31U, "Backup band ring count has changed");
static_assert(BackupMap::MetaOffset == 504U, "Backup metadata offset has changed");
static_assert(BackupMap::CommitOffset == 507U, "Backup commit marker offset has changed");
static_assert(BackupMap::CrcLength == 507U, "Backup CRC must cover bytes 0..506");
static_assert(BackupMap::CrcOffset == 508U, "Backup CRC offset has changed");
static_assert(BackupMap::SlotSize == 510U, "Backup slot size has changed");
static_assert(BackupMap::TotalSize == 1020U, "Backup total size has changed");

static_assert(BackupMap::TotalSize <= 1024U, "Backup slots do not fit internal EEPROM");

#if defined(E2END)
static_assert((E2END + 1UL) >= BackupMap::TotalSize, "Internal EEPROM is too small for two backup slots");
#endif

static_assert(BackupMap::SelectedBandOffset == BackupMap::GeneralOffset + BackupMap::GeneralSize,
              "Backup selected band offset is invalid");
static_assert(BackupMap::RingDataOffset == BackupMap::SelectedBandOffset + 1U,
              "Backup ring data offset is invalid");
static_assert(BackupMap::RingDataOffset + BackupMap::RingDataSize == BackupMap::MetaOffset,
              "Backup ring map does not fit the backup slot");
static_assert(BackupMap::VersionOffset == BackupMap::SignatureOffset + 1U &&
              BackupMap::SlotNumberOffset == BackupMap::VersionOffset + 1U &&
              BackupMap::CommitOffset == BackupMap::SlotNumberOffset + 1U,
              "Backup metadata layout is invalid");
static_assert(BackupMap::CrcOffset == BackupMap::CrcLength + 1U,
              "Backup CRC offset does not match its input length");
static_assert(BackupMap::CrcOffset + BackupMap::CrcSize == BackupMap::SlotSize,
              "Backup slot size does not match its CRC position");

// Слоты выбираются вызывающим кодом. Без аргумента используется слот 1.
void backup(uint8_t slot = 1);
void restore(uint8_t slot = 1);

static Eeprom24C32_64 AT24C32(0x50);
Si5351 si;
Encoder myEnc(2, 3); //порты подключения енкодера.
//Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
GyverOLED<SSD1306_128x32, OLED_BUFFER> display;
GyverDS18Single tempSensor(ONE_WIRE_BUS, false);
bool tempPowerKnown = false;
tmElements_t tm;


void setup() {

  Serial.begin(CAT_BAUD);
  Wire.setClock(100000L);

  //PTT control setup
  pinMode (pttpin, INPUT); // PTT pin input
  pinMode (txenpin, OUTPUT); // TX control pin output
  pinMode (rxenpin, OUTPUT); // ATU-100 control pin output
  digitalWrite (pttpin, LOW); // PTT pin pullup
  digitalWrite (txenpin, LOW); // TX control pin pullup
  digitalWrite (rxenpin, LOW); // ATU-100 control pin pullup

  //CW pin`s setup
  pinMode (dotpin, INPUT);			//CW dotpin input
  pinMode (dashpin, INPUT);         //CW dashpin input
  digitalWrite (dotpin, LOW);      // CW dotpin pin pullup Disable
  digitalWrite (dashpin, LOW);     // CW dashpin pin pullup Disable
  //pinMode (tonepin, OUTPUT); // CW semicontrol tonepin mode
  //digitalWrite(cwsemitonepin, 0);  // CW semicontrol tonepin GND


  // other pin`s setup
  pinMode(myEncBtn, INPUT);
  pinMode(fwdpin, INPUT);
  pinMode(revpin, INPUT);
  pinMode (10, OUTPUT);      // выход самоконтроля OC1B
  digitalWrite(10, LOW);
  monitorPwmInit();
  // настройка пинов 74hc595
  pinMode(latchPin, OUTPUT);
  pinMode(clockPin, OUTPUT);
  pinMode(dataPin, OUTPUT);
  digitalWrite(latchPin, LOW);
  digitalWrite(clockPin, LOW);
  digitalWrite(dataPin, LOW);
  //========================
  digitalWrite(myEncBtn, HIGH);
  analogReference(INTERNAL);
  tempsensorInit();
  memory(MEM_READ);
  enc_div = general_setting.mem_enc_div;
  si5351init();
  si5351correction();
  vfosetup();
  battmeter();
  powermeter();
  tempsensor ();
  timenow ();
  if (!digitalRead(myEncBtn)) menu = 100;
  display.init();
  display.clear();
  display.update();
  versionprint();
  mainscreen();

}

void loop() { // Главный цикл
  pttsensor();
  catservice();
  cw();
  rxtxcontrol();
  pushknob();
  readencoder(); //считать енкодер
  txsensor();
  battmeter();
  if (!menu) {
    if (txen) screenstep = 100;
    else screenstep = 1000;
    if (millis() - previousdsp >= screenstep) {
      storetomem();
      //battmeter();
      powermeter();
      tempsensor();
      timenow();
      mainscreen();
      previousdsp = millis();
    }
  }
}


void catQueueReply(uint8_t command, const uint8_t *data, uint8_t length) {
  if (catTxLength) return;
  catTxBuffer[0] = 0xFE;
  catTxBuffer[1] = 0xFE;
  catTxBuffer[2] = CAT_PC_ADDRESS;
  catTxBuffer[3] = CAT_RADIO_ADDRESS;
  catTxBuffer[4] = command;
  for (uint8_t i = 0; i < length; i++) catTxBuffer[5 + i] = data[i];
  catTxBuffer[5 + length] = 0xFD;
  catTxLength = length + 6;
}

void catQueueCode(uint8_t code) {
  if (catTxLength) return;
  catTxBuffer[0] = 0xFE;
  catTxBuffer[1] = 0xFE;
  catTxBuffer[2] = CAT_PC_ADDRESS;
  catTxBuffer[3] = CAT_RADIO_ADDRESS;
  catTxBuffer[4] = code;
  catTxBuffer[5] = 0xFD;
  catTxLength = 6;
}

void catSendPending() {
  if (!catTxLength) return;
  for (uint8_t i = 0; i < catTxLength; i++) {
    Serial.write(catTxBuffer[i]);
  }
  catTxLength = 0;
}

void catFrequencyToBcd(uint32_t frequency, uint8_t *data) {
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t low = frequency % 10UL;
    frequency /= 10UL;
    uint8_t high = frequency % 10UL;
    frequency /= 10UL;
    data[i] = (high << 4) | low;
  }
}

bool catBcdToFrequency(const uint8_t *data, uint32_t &frequency) {
  if (data[4]) return false;
  uint32_t factor = 1;
  frequency = 0;
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t low = data[i] & 0x0F;
    uint8_t high = data[i] >> 4;
    if (low > 9 || high > 9) return false;
    frequency += (uint32_t)low * factor;
    frequency += (uint32_t)high * factor * 10UL;
    factor *= 100UL;
  }
  return true;
}

void catHandleFrame() {
  if (catRxLength < 6 ||
      catRxBuffer[2] != CAT_RADIO_ADDRESS ||
      catRxBuffer[3] != CAT_PC_ADDRESS) return;

  uint8_t command = catRxBuffer[4];
  uint8_t dataLength = catRxLength - 6;
  const uint8_t *data = &catRxBuffer[5];
  uint8_t replyData[5];
  uint32_t frequency;

  switch (command) {
    case 0x03: // Read operating frequency.
      if (dataLength) {
        catQueueCode(0xFA);
        break;
      }
      catFrequencyToBcd(band_setting.vfo_freq, replyData);
      catQueueReply(0x03, replyData, 5);
      break;

    case 0x05: // Set operating frequency.
      if (dataLength != 5 || !catBcdToFrequency(data, frequency) ||
          frequency < (uint32_t)band_setting.min_freq * 100000UL ||
          frequency > (uint32_t)band_setting.max_freq * 100000UL) {
        catQueueCode(0xFA);
        break;
      }
      if (frequency != band_setting.vfo_freq) {
        band_setting.vfo_freq = frequency;
        applyVfoChange(0);
        mainscreen();
      }
      catQueueCode(0xFB);
      break;

    case 0x04: // Read operating mode; fixed filter 1.
      if (dataLength) {
        catQueueCode(0xFA);
        break;
      }
      replyData[0] = band_setting.mode ? 0x01 : 0x00;
      replyData[1] = 0x01;
      catQueueReply(0x04, replyData, 2);
      break;

    case 0x06: // Set LSB/USB mode; filter 1 only.
      if ((dataLength != 1 && dataLength != 2) ||
          data[0] > 0x01 ||
          (dataLength == 2 && data[1] != 0x01)) {
        catQueueCode(0xFA);
        break;
      }
      if ((bool)data[0] != band_setting.mode) {
        band_setting.mode = data[0];
        applyVfoChange(0);
        mainscreen();
      }
      catQueueCode(0xFB);
      break;

    case 0x19: // Read transceiver ID.
      if (dataLength == 1 && data[0] == 0x00) {
        replyData[0] = 0x00;
        replyData[1] = CAT_RADIO_ADDRESS;
        catQueueReply(0x19, replyData, 2);
      }
      else {
        catQueueCode(0xFA);
      }
      break;

    case 0x1C: // RX/TX status and CAT PTT.
      if (dataLength == 1 && data[0] == 0x00) {
        replyData[0] = 0x00;
        replyData[1] = txen ? 0x01 : 0x00;
        catQueueReply(0x1C, replyData, 2);
      }
      else if (dataLength == 2 && data[0] == 0x00 && data[1] <= 0x01) {
        bool request = data[1] == 0x01;
        if (request != catPttRequest) {
          catPttRequest = request;
          vfosetup();
        }
        catQueueCode(0xFB);
      }
      else {
        catQueueCode(0xFA);
      }
      break;

    default:
      catQueueCode(0xFA);
      break;
  }
}

void catservice() {
  catSendPending();
  if (catTxLength) return;

  while (Serial.available() && !catTxLength) {
    uint8_t value = (uint8_t)Serial.read();

    if (!catRxLength) {
      if (value == 0xFE) catRxBuffer[catRxLength++] = value;
      continue;
    }

    if (value == 0xFE) {
      if (catRxLength == 1) catRxBuffer[catRxLength++] = value;
      else {
        catRxBuffer[0] = value;
        catRxLength = 1;
      }
      continue;
    }

    if (catRxLength == 1) {
      catRxLength = 0;
      continue;
    }

    if (catRxLength < CAT_RX_BUFFER_SIZE) {
      catRxBuffer[catRxLength++] = value;
      if (value == 0xFD) {
        catHandleFrame();
        catRxLength = 0;
      }
    }
    else {
      catRxLength = 0;
    }
  }

  // Transceive: send the latest state after a front-panel change.
  if (!catTxLength && !catRxLength && catChangeFlags) {
    if (catChangeFlags & CAT_CHANGE_FREQ) {
      uint8_t frequencyData[5];
      catFrequencyToBcd(band_setting.vfo_freq, frequencyData);
      catQueueReply(0x00, frequencyData, 5);
      catChangeFlags &= (uint8_t)~CAT_CHANGE_FREQ;
    }
    else if (catChangeFlags & CAT_CHANGE_MODE) {
      uint8_t mode = band_setting.mode ? 0x01 : 0x00;
      catQueueReply(0x01, &mode, 1);
      catChangeFlags &= (uint8_t)~CAT_CHANGE_MODE;
    }
  }

  catSendPending();
}

void timenow () {
  if (timesetup) {
    tm.Second = 0;
    RTC.write(tm);
    timesetup = false;
  }
  else {
    if (millis() - previoustime > 1000 || !previoustime) {
      previoustime = millis();
      if (!RTC.read(tm)) {
        if (RTC.chipPresent()) {
          tm.Hour = 0;  tm.Minute = 0; tm.Second = 0;
          RTC.write(tm);
        }
      }
    }
  }
}

bool tempsensorInit()
{
  uint8_t power = tempSensor.readPower();

  if (power == DS18_EXTERNAL)
  {
    tempSensor.setParasite(false);
    tempPowerKnown = true;
  }
  else if (power == DS18_PARASITE)
  {
    tempSensor.setParasite(true);
    tempPowerKnown = true;
  }
  else
  {
    tempSensor.setParasite(false);
    tempPowerKnown = false;
    return false;
  }

  // Узнаём фактическое разрешение, не меняя настройку датчика.
  uint8_t resolution = tempSensor.readResolution();
  if (resolution >= 9 && resolution <= 12)
    tempSensor.applyResolution(resolution);

  return true;
}

void tempsensor()
{
  uint32_t now = millis();

  // Запускаем новое измерение не чаще одного раза в секунду.
  if (!reqtemp && now - previoustemp >= 1000UL)
  {
    // Если датчика не было при включении, повторяем обнаружение.
    if (!tempPowerKnown && !tempsensorInit())
    {
      temperature = -126;
      temperature += general_setting.temp_cal;
      previoustemp = now;
      return;
    }

    if (tempSensor.requestTemp())
    {
      reqtemp = true;
      previoustemp = now;
    }
    else
    {
      temperature = -126;
      temperature += general_setting.temp_cal;
      previoustemp = now;
    }
  }

  // Читаем только после полного времени преобразования для текущего разрешения.
  if (reqtemp && tempSensor.ready())
  {
    if (tempSensor.readTemp())
    {
      // GyverDS18 хранит температуру в единицах 1/16 °C.
      // +8 и деление на 16 сохраняют прежнее округление.
      int16_t raw = tempSensor.getTempRaw();
      //temperature = (int8_t)(((int32_t)raw + 8L) / 16L);
      temperature = (int8_t)((raw >= 0 ? raw + 8 : raw - 8) / 16);
    }
    else
    {
      temperature = -126;
    }

    temperature += general_setting.temp_cal;

    reqtemp = false;
    previoustemp = now;
  }
}

void txsensor () {
  bool txsens = digitalRead(txsenspin);
  //Если радио на приеме и нажали ТХ то txen = true
  if (txsens && !txen) {
    txen = true;
    bpfset();
    vfosetup();
    mainscreen();
  }
  //Если радио на передаче и отпустили ТХ то txen = false
  if (!txsens && txen) {
    txen = false;
    bpfset();
    vfosetup();
    mainscreen();
  }
}

void pushknob () {  // Обработка нажатия на кноб

  bool knobdown = digitalRead(myEncBtn);   //Читаем состояние кноба
  if (!knobdown && knobup) {   //Если кноб был отпущен, но нажат сейчас
    knobup = false;   // отмечаем флаг что нажат
    knobMillis = millis();  // запускаем таймер для антидребезга
  }

  if (knobdown && !knobup) {              //Если кноб нажат
    knobup = true;                        // отмечаем флаг что кноб отпущен
    oldPosition = myEnc.read() / enc_div; //обнуляем положение энкодера, избавляет от случайных поворотов во время нажатия
    if (general_setting.reverse_encoder) oldPosition *= (-1);
    long knobupmillis = millis();
    if (knobupmillis - knobMillis >= 1000) { //Если длительное нажатие
      if (menu == 0) {
        if (general_setting.cmode) menu = 23;
        else menu = 20;// Если долгое нажатие на главном экране, то перейти в юзерменю
      }
      else if (menu != 0) {
        if (menu == 25 || menu == 31) {
          cw(CW_BREAK);
          cwMenuExitPending = morsePlaying;
          if (!cwMenuExitPending) menu = 0;
        }
        else {
          menu = 0; // Если долгое нажатие не на главном экране, то перейти на главный экран
        }
      }
    }

    if (knobupmillis - knobMillis < 1000 && knobupmillis - knobMillis > 100) { //Если кноб отпущен и был нажат и времени от таймера прошло 100Мс
      const uint8_t previousMenu = menu;
      if (menu < 9 && menu > 0 && actfmenuf)  //Если 0<меню<9 и крутили енкодер в быстром меню, то выйти на главный экран
      {
        actfmenuf = false;
        menu = 0;
      }
      else {
        menu ++; //Переходим на меню дальше
        if (menu == 7) menu = 0; //Если меню 7 выйти на главный экран
        if (menu > 34 && menu < 100) menu = 20; //Если меню > 34 но < 100 перейти на меню 20
        if (menu > 112) menu = 100; //Если меню больше 112 перейти на меню 100
      }
      if (!general_setting.number_of_bands && (menu == 1 || menu == 100)) menu++; // Если каналы не настроены, то нет меню 1 и 100
      if (general_setting.cmode && general_setting.number_of_bands) { // В канальном режиме пропускаем диапазонные и энкодерные настройки.
        switch (menu) {
          case 2:
          case 3: menu = 0;
            break;
          case 20:
          case 21:
          case 22:
          case 33:
          case 34: menu = 23;
            break;
        }
      }

      if ((previousMenu == 25 || previousMenu == 31) && menu != previousMenu) {
        cw(CW_BREAK);
      }

      //if (menu == 104) band_setting.mode = false;
      //if (menu == 105) band_setting.mode = true;
    }
    mainscreen();
  }

  if (cwMenuExitPending && !morsePlaying) {
    cwMenuExitPending = false;
    menu = 0;
    mainscreen();
  }
}

void storetomem() { // Если крутили енкодер, то через 10 секунд все сохранить

  if ((millis() - actenc > SAVE_DELAY) && actencf && !txen) {
    actenc = millis();
    if (memory(MEM_WRITE)) actencf = false;
  }
}

// -------- Вспомогательные функции для readencoder() --------
// Единая логика инкремента/декремента с ограничением диапазона.
// Полностью эквивалентна прежнему набору if(...) + constrain(...)
// (с учётом того, что constrain после if даёт тот же результат).

template <typename T>
inline void adjustValue(T &value, bool inc, bool dec, T minVal, T maxVal) {
  if (inc && value < maxVal) value++;
  if (dec && value > minVal) value--;
  value = (T)constrain(value, minVal, maxVal);
}

template <typename T>
inline void adjustValueBy(T &value, bool inc, bool dec, T minVal, T maxVal, T step) {
  if (inc && value < maxVal) value += step;
  if (dec && value > minVal) value -= step;
  value = (T)constrain(value, minVal, maxVal);
}

void applyVfoChange(uint8_t catNotify) {
  vfosetup();
  actencf = true;
  actenc = millis();
  catChangeFlags |= catNotify;
}

void readencoder() { // работа с енкодером
  long newPosition;
  newPosition = myEnc.read() / enc_div;
  if (general_setting.reverse_encoder) newPosition *= (-1);
  if (newPosition != oldPosition && digitalRead(myEncBtn)) { // ЕСЛИ КРУТИЛИ энкодер
    if (menu > 0 && menu < 9) actfmenuf = true; // Если крутили энкодер в быстром меню - флаг вверх!
    if ((actenc + minEncSpeed) >= millis()) {
      const bool inc = (newPosition > oldPosition);
      const bool dec = (newPosition < oldPosition);

      switch (menu) {
        case 0: //Основная настройка частоты
          if (!general_setting.cmode) {
            if (newPosition > oldPosition && band_setting.vfo_freq <= band_setting.max_freq * 100000UL) {
              if (band_setting.vfo_freq % (arraystp[general_setting.stp] * 10UL)) {
                band_setting.vfo_freq = band_setting.vfo_freq + (arraystp[general_setting.stp] * 10UL) - (band_setting.vfo_freq % (arraystp[general_setting.stp] * 10UL));
              }
              else {
                band_setting.vfo_freq = band_setting.vfo_freq + (arraystp[general_setting.stp] * 10UL);
              }
            }
            if (newPosition < oldPosition && band_setting.vfo_freq >= band_setting.min_freq * 100000UL) {
              if (band_setting.vfo_freq % (arraystp[general_setting.stp] * 10UL)) {
                band_setting.vfo_freq = band_setting.vfo_freq - (band_setting.vfo_freq % (arraystp[general_setting.stp] * 10UL));
              }
              else {
                band_setting.vfo_freq = band_setting.vfo_freq - (arraystp[general_setting.stp] * 10UL);
              }
            }
            if (band_setting.vfo_freq < band_setting.min_freq * 100000UL) band_setting.vfo_freq = band_setting.min_freq * 100000UL;
            if (band_setting.vfo_freq > band_setting.max_freq * 100000UL) band_setting.vfo_freq = band_setting.max_freq * 100000UL;
            applyVfoChange(CAT_CHANGE_FREQ);
          }
          break;

        case 1: //Переключение каналов
          adjustValue(band, inc, dec, (uint8_t)0, general_setting.number_of_bands);
          memory(MEM_READ);
          applyVfoChange(CAT_CHANGE_FREQ | CAT_CHANGE_MODE);
          break;

        case 2: //Настройка ШАГА настройки
          adjustValue(general_setting.stp, inc, dec,
                      (uint8_t)0,
                      (uint8_t)(sizeof(arraystp) / sizeof(arraystp[0]) - 1));
          break;

        case 3: //Переключение LSB|USB.
          band_setting.mode = !band_setting.mode;
          applyVfoChange(CAT_CHANGE_MODE);
          break;

        case 4: //Переключение If-Shift.
          adjustValueBy(general_setting.if_shift, inc, dec,
                        (int32_t) - 3000, (int32_t)3000, (int32_t)50);
          vfosetup();
          break;

        case 5: //Переключение PowerDoubler.
          general_setting.PowerDoubler = !general_setting.PowerDoubler;
          bpfset();
          break;

        case 6: //Переключение АРУ.
          general_setting.ALC_RX = !general_setting.ALC_RX;
          bpfset();
          break;

        case 20: //Настройка min_freq
          adjustValue(band_setting.min_freq, inc, dec,
                      (uint32_t)min_hardware_freq,
                      band_setting.max_freq - 1UL);
          break;

        case 21: //Настройка maxfreq
          adjustValue(band_setting.max_freq, inc, dec,
                      band_setting.min_freq + 1UL,
                      (uint32_t)max_hardware_freq);
          break;

        case 22: // Настройка количества каналов
          adjustValue(general_setting.number_of_bands, inc, dec,
                      (uint8_t)0, (uint8_t)max_number_of_bands);
          if (band > general_setting.number_of_bands) band = general_setting.number_of_bands;
          break;

        case 23: //Настройка Часов
          adjustValue(tm.Hour, inc, dec, (uint8_t)0, (uint8_t)23);
          timesetup = true;
          break;

        case 24: //Настройка Минут
          adjustValue(tm.Minute, inc, dec, (uint8_t)0, (uint8_t)59);
          timesetup = true;
          break;

        case 25: // Громкость самоконтроля, биты 4–7.
          {
            uint8_t volume = (general_setting.cwtype & CWT_VOLUME_MASK) >> 4;
            adjustValue(volume, inc, dec, (uint8_t)0, (uint8_t)15);
            general_setting.cwtype =
              (general_setting.cwtype & (uint8_t)~CWT_VOLUME_MASK) | (volume << 4);
            cw("CQ CQ CQ");
          }
          break;

        case 26: // Тип CW-ключа: BUG / Paddle (бит 0).
          if (inc) general_setting.cwtype |= CWT_PADDLE;
          if (dec) general_setting.cwtype &= (uint8_t)~CWT_PADDLE;
          break;

        case 27: // Алгоритм Paddle: Iambic A / B (бит 1).
          if (inc) general_setting.cwtype |= CWT_IAMBIC_B;
          if (dec) general_setting.cwtype &= (uint8_t)~CWT_IAMBIC_B;
          break;

        case 28: // Раскладка Paddle: Normal / REV (бит 2).
          if (inc) general_setting.cwtype |= CWT_REVERSE;
          if (dec) general_setting.cwtype &= (uint8_t)~CWT_REVERSE;
          break;

        case 29: // Выход CW: обучение / TX разрешён (бит 3).
          if (inc) general_setting.cwtype |= CWT_TX_ENABLE;
          if (dec) general_setting.cwtype &= (uint8_t)~CWT_TX_ENABLE;
          break;

        case 30: // Настройка CW-Delay.
          adjustValue(general_setting.cwdelay, inc, dec, (uint8_t)10, (uint8_t)255);
          break;

        case 31: // Настройка CW-Tone, 300–2550 Гц.
          adjustValue(general_setting.cwtone, inc, dec, (uint8_t)30, (uint8_t)255);
          cw("CQ CQ CQ");
          break;

        case 32: // Скорость Paddle, WPM.
          adjustValue(general_setting.cwWPM, inc, dec, (uint8_t)5, (uint8_t)40);
          break;

        case 33: // Настройка делителя импульсов энкодера.
          adjustValue(general_setting.mem_enc_div, inc, dec, (uint8_t)1, (uint8_t)255);
          break;

        case 34: // Инверсия энкодера.
          if (general_setting.reverse_encoder) {
            general_setting.reverse_encoder = false;
          }
          else {
            general_setting.reverse_encoder = true;
          }
          newPosition *= (-1);
          break;

        case 100: //Канальный режим.
          general_setting.cmode = !general_setting.cmode;
          break;

        case 101: //Настройка калибровки по питанию
          adjustValue(general_setting.batt_cal, inc, dec, (uint8_t)100, (uint8_t)254);
          break;

        case 102: //Калибровка термодатчика
          adjustValue(general_setting.temp_cal, inc, dec, (int8_t) - 30, (int8_t)30);
          break;

        case 103: //Частота кварца синтезатора
          adjustValueBy(general_setting.Si_Xtall_Freq, inc, dec,
                        (uint32_t)Si_Xtall_MinFreq,
                        (uint32_t)Si_Xtall_MaxFreq,
                        (uint32_t)arraystp[general_setting.stp]);
          si5351correction();
          vfosetup();
          break;

        case 104: //F2 LSB
          adjustValueBy(general_setting.lsb_lo_freq, inc, dec,
                        (uint32_t)lo_min_freq,
                        (uint32_t)lo_max_freq,
                        (uint32_t)arraystp[general_setting.stp]);
          vfosetup();
          break;

        case 105: //F2 USB
          adjustValueBy(general_setting.usb_lo_freq, inc, dec,
                        (uint32_t)lo_min_freq,
                        (uint32_t)lo_max_freq,
                        (uint32_t)arraystp[general_setting.stp]);
          vfosetup();
          break;

        case 106: //F1
          adjustValueBy(general_setting.bfo_freq, inc, dec,
                        (uint32_t)bfo_min_freq,
                        (uint32_t)bfo_max_freq,
                        (uint32_t)arraystp[general_setting.stp]);
          vfosetup();
          break;

        case 107: //Настройка границы b1 переключения ФНЧ передатчика * 100кГц
          adjustValue(general_setting.b1, inc, dec,
                      (uint8_t)(min_hardware_freq + 1),
                      (uint8_t)(general_setting.b2 - 1));
          bpfset();
          break;

        case 108: //Настройка границы b2 переключения ФНЧ передатчика * 100кГц
          adjustValue(general_setting.b2, inc, dec,
                      (uint8_t)(general_setting.b1 + 1),
                      (uint8_t)(general_setting.b3 - 1));
          bpfset();
          break;

        case 109: //Настройка границы b3 переключения ФНЧ передатчика * 100кГц
          adjustValue(general_setting.b3, inc, dec,
                      (uint8_t)(general_setting.b2 + 1),
                      (uint8_t)(general_setting.b4 - 1));
          bpfset();
          break;

        case 110: //Настройка границы b4 переключения ФНЧ передатчика * 100кГц
          adjustValue(general_setting.b4, inc, dec,
                      (uint8_t)(general_setting.b3 + 1),
                      (uint8_t)252);
          bpfset();
          break;

        case 111: // Резервное копирование настроек
          adjustValue(backup_index, inc, dec, (uint8_t)0, (uint8_t)10);
          if (backup_index == 10) {
            //oldPosition = newPosition;
            backup();
          }
          break;

        case 112: // Резервное восстановение настроек
          adjustValue(restore_index, inc, dec, (uint8_t)0, (uint8_t)10);
          if (restore_index == 10) {
            //oldPosition = newPosition;
            restore();
          }
          break;

      }
      if (!general_setting.cmode)actencf = true;
      if (menu && general_setting.cmode)actencf = true;
      mainscreen();
    }
    actenc = millis();
    oldPosition = newPosition;
  }
}

void powermeter () { // Измеритель уровня выхода
  //fwdpower = constrain(analogRead(fwdpin), 1, 1023);
  //revpower = constrain(analogRead(revpin), 1, 1023);
  analogRead(fwdpin);
  fwdpower = (11 * fwdpower + 5 * (analogRead(fwdpin) + 1)) >> 4;
  analogRead(revpin);
  revpower = (11 * revpower + 5 * (analogRead(revpin) + 1)) >> 4;
}

void battmeter () { // Измеритель напряжения питания
  //rawbatt = analogRead(mybattpin);
  rawbatt = (14 * rawbatt + 2 * (analogRead(mybattpin))) >> 4; // Крутой фильтр для усреднения показаний вольтметра!!!
  //mybatt = map(rawbatt, 0, 1023, 0, general_setting.batt_cal);
  mybatt = (uint16_t)(((uint32_t)rawbatt * general_setting.batt_cal) / 1023UL);
}


void drawPowerBar(uint8_t y, uint16_t pixels) {
  if (pixels > 248) pixels = 248;

  bool lower = (y == 28);
  uint8_t shift = lower ? 4 : 0;
  uint8_t pattern = 0x0F << shift;

  uint8_t full = pixels >> 2;
  uint8_t rem = pixels & 3;

  display.setCursorXY(x00 - 1, lower ? 24 : 23);

  while (full) {
    display.drawByte(pattern);
    --full;
  }

  if (rem) {
    uint8_t tail = (0x0F << (4 - rem)) & 0x0F;
    display.drawByte(tail << shift);
  }
}

void mainscreen() { //Процедура рисования главного экрана
  display.clear();
  display.home();
  //display.setTextColor(WHITE);
  display.setScale(3);
  if (menu) display.setContrast(FullContrast);
  switch (menu) {

    case 0: //Если не в меню, то рисовать главный экран
      //Вывод частоты на дисплей
      if ((band_setting.vfo_freq / 1000000) < 10) display.print(F(" "));
      display.print(band_setting.vfo_freq / 1000000);//Вывод МГц
      display.setCursorXY(41, 0); //Переводим курсор чуть правее текущего положения
      if ((band_setting.vfo_freq % 1000000) / 1000 < 100) display.print(F("0"));
      if ((band_setting.vfo_freq % 1000000) / 1000 < 10) display.print(F("0"));
      display.print((band_setting.vfo_freq % 1000000) / 1000); //Выводим КГц
      display.setScale(2); // Для сотен и десятков герц делаем шрифт поменьше
      display.setCursorXY(100, 7); //Переводим курсор чуть ниже текущего положения
      if ((band_setting.vfo_freq % 1000) / 10 < 10) display.print(F("0")); //Если герц <10 то выводим "0" перед ними.
      display.print((band_setting.vfo_freq % 1000) / 10);

      display.setScale(1);// Ставим маленький шрифт
      display.setCursorXY(0, 24); //Выводим вторую строку на дисплей
      if (mybatt - 100 < 0) display.print(F(" "));
      display.print(mybatt / 10);
      display.print(F("."));
      display.print(mybatt % 10);
      display.print(F(" "));
      //display.setTextSize(1);
      //if (ptten) display.print(F("PTT"));
      //if (cwtxen) display.print(F("CWtxen"));

      if (txen) {//Если передача, то вывод показометра мощности
        if (general_setting.PowerDoubler) {
          display.print(F("В"));
        }
        else {
          display.print(F("Н"));
        }
        // Если оба детектора показывают ноль, числовое значение КСВ не выводим.
        if (fwdpower || revpower) {
          // Сначала сравниваем значения: беззнаковое вычитание при REV > FWD переполняется.
          if (fwdpower <= revpower) {
            display.print(F("---"));
          }
          else {
            // Считаем КСВ в сотых долях, используя 32 бита для суммы и произведения.
            uint32_t swr100 = (((uint32_t)fwdpower + (uint32_t)revpower) * 100UL) /
                              ((uint32_t)fwdpower - (uint32_t)revpower);

            if (swr100 <= 999UL) {
              // До 9.99 сохраняем прежнюю точность — две цифры после точки.
              if ((swr100 / 100UL) < 10UL) display.print(F(" "));
              display.print(swr100 / 100UL);
              display.print(F("."));
              uint8_t swrFraction = (uint8_t)(swr100 % 100UL);
              if (swrFraction < 10) display.print(F("0"));
              display.print(swrFraction);
            }
            else {
              // Выше 9.99 округляем до десятых: прибавляем 5 сотых перед делением на 10.
              uint32_t swr10 = (swr100 + 5UL) / 10UL;

              // Не даём отображаемому значению превысить 99.9.
              if (swr10 > 999UL) swr10 = 999UL;

              display.print(swr10 / 10UL);
              display.print(F("."));
              display.print(swr10 % 10UL);
            }
          }
        }
        //display.rect(x00, 23, x00 + map(fwdpower, 1, 1024, 0, (127-x00)), 26, OLED_FILL);
        //display.rect(x00, 28, x00 + map(revpower, 1, 1024, 0, (127-x00)), 31, OLED_FILL);

        //uint16_t fwdPixels = map(fwdpower, 1, 744, 0, (128-x00)<<2);
        //uint16_t revPixels = map(revpower, 1, 744, 0, (128-x00)<<2);

        uint16_t fwdPixels = fwdpower / 3;
        uint16_t revPixels = revpower / 3;

        //if (fwdPixels >= 4) display.rect(x00, 23, x00 + (fwdPixels >> 2) - 1, 26, OLED_FILL);
        //if (fwdPixels & 3) display.rect(x00 + (fwdPixels >> 2), 27 - (fwdPixels & 3), x00 + (fwdPixels >> 2), 26, OLED_FILL);


        //if (revPixels >= 4) display.rect(x00, 28, x00 + (revPixels >> 2) - 1, 31, OLED_FILL);
        //if (revPixels & 3) display.rect(x00 + (revPixels >> 2), 32 - (revPixels & 3), x00 + (revPixels >> 2), 31, OLED_FILL);

        drawPowerBar(23, fwdPixels);
        drawPowerBar(28, revPixels);
      }
      else {// Если прием, то рисовать температуру часы, полосу и диапазон
        //char ddot
        if (temperature >= -50 && temperature <= 50) {
          if (temperature >= 0) display.print(F(" "));
          display.print(temperature);
          drawIcon8x8(1);
          display.print(F("C"));
        }
        else {
          display.print(F(" err "));
        }
        if (actencf) {
          display.print(F(" "));
          display.setContrast(FullContrast);
        }
        else {
          display.print(F("."));
          display.setContrast(LowContrast);
        }
        if (tm.Hour < 10) display.print(F(" "));
        display.print(tm.Hour);
        if (tm.Second % 2) {
          display.print(F(":"));
        }
        else {
          display.print(F(" "));
        }
        if (tm.Minute < 10) display.print(F("0"));
        display.print(tm.Minute);
        if (band_setting.mode) {
          display.print(F(" В"));
        }
        else {
          display.print(F(" Н"));
        }
        if (band < 10) display.print(F(" "));
        display.print(band);
      }
      break;

    case 1: //Меню 1 - канал
      if (band < 10)display.print(F(" ")); // Если номер канала меньше 10 добавить пробел
      display.print(band); // выводим номер канала
      display.setScale(2); // Делаем меньше шрифт
      display.setCursorXY(41, 7);
      if ((band_setting.vfo_freq / 1000000) < 10) display.print(F(" ")); // Если частота меньше 10 МГц, в начале пробел
      display.print(band_setting.vfo_freq / 1000000); // Вывод МГц
      display.setCursorXY(68, 7);
      if ((band_setting.vfo_freq % 1000000) / 1000 < 100) display.print(F("0"));
      if ((band_setting.vfo_freq % 1000000) / 1000 < 10) display.print(F("0"));
      display.print((band_setting.vfo_freq % 1000000) / 1000); //Выводим КГц
      display.setScale(1); // Для сотен и десятков герц делаем шрифт поменьше
      display.setCursor(108, 0); //Переводим курсор чуть выше текущего положения
      if (band_setting.mode) {
        display.print(F("ВБП"));
      }
      else
      {
        display.print(F("НБП"));
      }
      display.setCursorXY(108, 14);
      if ((band_setting.vfo_freq % 1000) / 10 < 10) display.print(F("0")); //Если герц <10 то выводим "0" перед ними.
      display.print((band_setting.vfo_freq % 1000) / 10);
      display.setCursorXY(0, 24); // Переносим курсор на место начала второй строки
      display.print(menu);

      display.print(F(" Выб. КАНАЛ 0 <=> "));
      display.print(general_setting.number_of_bands);
      break;

    case 2: //Меню 2 - шаг настройки
      display.println(arraystp[general_setting.stp] * 10UL);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Шаг Гц"));
      break;

    case 3: //Меню 3 - LSB|USB
      if (band_setting.mode) {
        display.println(F("ВБП"));
      }
      else
      {
        display.println(F("НБП"));
      }
      display.setScale(1);
      display.print(menu);
      display.println(F(" Выбор ВБП/НБП"));
      break;

    case 4: //Настройка IF - Shift
      display.println(general_setting.if_shift);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Сдвиг ПЧ "));
      drawIcon8x8(0);
      display.println(F("Гц"));
      break;

    case 5: // Hi-Lo power
      if (general_setting.PowerDoubler) {
        display.println(F("Высокая"));
      }
      else
      {
        display.println(F("Низкая"));
      }
      display.setScale(1);
      display.print(menu);
      display.println(F(" Мощность УМ"));
      break;

    case 6: // ALC-RX
      if (general_setting.ALC_RX) {
        display.println(F("Выкл"));
      }
      else
      {
        display.println(F("Вкл"));
      }
      display.setScale(1);
      display.print(menu);
      display.println(F(" АРУ ПРМ"));
      break;

    //-----------------------------USER MENU Display-------------------------//
    case 20: //Настройка min_freq
      display.println(band_setting.min_freq * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Мин. Частота "));
      drawIcon8x8(0);
      display.print(F("кГц"));
      break;

    case 21: //Настройка maxfreq
      display.println(band_setting.max_freq * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Макс. Частота "));
      drawIcon8x8(0);
      display.print(F("кГц"));
      break;

    case 22: //Количество каналов
      display.println(general_setting.number_of_bands);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Всего каналов"));
      break;


    case 23: //Меню 12 - Настройка Часов
      if (tm.Hour < 10) display.print(F("0"));
      display.println(tm.Hour);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Уст. Часов"));
      break;

    case 24: //Меню 13 - Настройка Минут
      if (tm.Minute < 10) display.print(F("0"));
      display.println(tm.Minute);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Уст. Минут"));
      break;

    case 25: // Громкость самоконтроля.
      display.println((general_setting.cwtype & CWT_VOLUME_MASK) >> 4);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Громкость СК"));
      break;

    case 26: // Тип CW-ключа Прямой / Ямбик.
      if (general_setting.cwtype & CWT_PADDLE) {
        display.println(F("Ямбик"));
      }
      else {
        display.println(F("Прямой"));
      }
      display.setScale(1);
      display.print(menu);
      display.print(F(" Тип CW-ключа"));
      break;

    case 27: // Режим Ямбик A / B.
      if (general_setting.cwtype & CWT_IAMBIC_B) {
        display.println(F("В"));
      }
      else {
        display.println(F("А"));
      }
      display.setScale(1);
      display.print(menu);
      display.print(F(" Режим Ямбик"));
      break;

    case 28: // Раскладка Ямбик Normal / REV.
      if (general_setting.cwtype & CWT_REVERSE) {
        display.println(F("Да"));
      }
      else {
        display.println(F("Нет"));
      }
      display.setScale(1);
      display.print(menu);
      display.print(F(" Реверс Ямбик"));
      break;

    case 29: // Обучение / разрешение TX.
      if (general_setting.cwtype & CWT_TX_ENABLE) {
        display.println(F("Нет"));
      }
      else {
        display.println(F("Да"));
      }
      display.setScale(1);
      display.print(menu);
      display.print(F(" Обучение CW"));
      break;

    case 30: // Настройка CW-Delay.
      display.println(general_setting.cwdelay * 10);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Задержка CW"));
      break;

    case 31: // Настройка CW-Tone.
      display.println(general_setting.cwtone * 10);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Тон CW Гц"));
      break;

    case 32: // Скорость Ямбик.
      display.println(general_setting.cwWPM);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Ямбик WPM"));
      break;

    case 33: // Делитель импульсов энкодера.
      display.println(general_setting.mem_enc_div);
      display.setScale(1);
      display.print(menu);
      display.print(F(" !Делитель энкодера!"));
      break;

    case 34: // Инверсия энкодера.
      if (general_setting.reverse_encoder) {
        display.println(F("Да"));
      }
      else
      {
        display.println(F("Нет"));
      }
      display.setScale(1);
      display.print(menu);
      display.println(F(" Реверс энкодера"));
      break;

    //-------------------------------------SETUP MENU DISPLAY--------------------------------------//

    case 100: //Channel mode
      if (general_setting.cmode) {
        display.println(F("Да"));
      }
      else
      {
        display.println(F("Нет"));
      }
      display.setScale(1);
      display.print(menu);
      display.println(F(" Вкл кан. режим"));
      break;


    case 101: //Меню 10 - Настройка калибровки по питанию
      display.println(general_setting.batt_cal);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Батарея "));
      if (mybatt - 100 < 0) display.print(F("0"));
      display.print(mybatt / 10);
      display.print(F("."));
      display.print(mybatt % 10);
      display.print(F(" В"));
      break;

    case 102: //Калибровка термодатчика
      display.println(general_setting.temp_cal);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Температура"));
      drawIcon8x8(1);
      drawIcon8x8(0);
      display.print(F("C"));
      break;

    case 103: //Настройка калибровки кварца
      display.setScale(2);
      display.println(general_setting.Si_Xtall_Freq);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Калибровка кварца"));
      drawIcon8x8(0);
      display.print(F("Гц"));
      break;


    case 104: //Настройка LO LSB
      display.setScale(2);
      display.println(general_setting.lsb_lo_freq);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Опора НБП"));
      drawIcon8x8(0);
      display.print(F("Гц"));
      break;


    case 105: //Настройка LO USB
      display.setScale(2);
      display.println(general_setting.usb_lo_freq);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Опора ВБП"));
      drawIcon8x8(0);
      display.print(F("Гц"));
      break;

    case 106: //Настройка BFO
      display.setScale(2);
      display.println(general_setting.bfo_freq);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Опора 2ПЧ "));
      drawIcon8x8(0);
      display.print(F("Гц"));
      break;

    case 107: //Настройка b1 bpf
      display.println(general_setting.b1 * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Граница ДПФ1 "));
      display.print(F("кГц"));
      break;

    case 108: //Настройка b2 bpf
      display.println(general_setting.b2 * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Граница ДПФ2 "));
      display.print(F("кГц"));
      break;

    case 109: //Настройка b3 bpf
      display.println(general_setting.b3 * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Граница ДПФ3 "));
      display.print(F("кГц"));
      break;

    case 110: //Настройка b4 bpf
      display.println(general_setting.b4 * 100);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Граница ДПФ4 "));
      display.print(F("кГц"));
      break;

    case 111: //Backup Setting
      display.println(backup_index);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Резерв => 10"));
      break;

    case 112: //Restore setting
      display.println(restore_index);
      display.setScale(1);
      display.print(menu);
      display.print(F(" Восстанов => 10"));
      break;
  }
  display.update();
  //debug();

}

void vfosetup() {
  if (cwtxen && !(general_setting.cwtype & CWT_TX_ENABLE)) return;

  uint32_t lo_freq = band_setting.mode ? general_setting.usb_lo_freq : general_setting.lsb_lo_freq;
  uint32_t f0 = band_setting.vfo_freq + general_setting.bfo_freq + lo_freq;
  uint32_t f1 = lo_freq;

  if (cwtxen) { // Передача CW
    if (cwkeydown) {
      if (band_setting.mode) f1 -= general_setting.cwtone * 10UL; // USB
      else f1 += general_setting.cwtone * 10UL; // LSB
    }
    else {
      f1 = 0;
    }
  }
  else if (antTuneActive) { // Настройка антенны
    if (band_setting.mode) f1 -= ANT_TUNE_SHIFT_HZ; // USB
    else f1 += ANT_TUNE_SHIFT_HZ; // LSB
  }
  else if (!txen) { // Приём
    f0 += general_setting.if_shift;
    f1 += general_setting.if_shift;
  }

  si.set_freq(f0, f1, general_setting.bfo_freq);
  bpfset();
}


void si5351init() {
  si.setup(3, 3, 3);
  si.cload(si_cload);
}

void si5351correction() {
  si.set_xtal_freq(general_setting.Si_Xtall_Freq);
  si.update_freq(0);
  si.update_freq(1);
  //si.update_freq(2);
}


/*
   Кольцевая память AT24C32.
   Общие настройки (0..39) сохраняют прежний формат и прежнюю CRC.
   Диапазоны 0..30: 31 кольцо по 128 байт, запись 15 байт.
   Выбор диапазона: отдельное кольцо 88 байт, запись 3 байта.
   Внешний интерфейс: memory(MEM_READ) и memory(MEM_WRITE).
*/

static uint8_t memoryGeneralBand = 0;
static bool memoryInitialized = false;

static bool memoryBandCacheValid = false;
static bool memoryBandHasRecord = false;
static uint8_t memoryCachedBand = 0;
static uint8_t memoryBandLastPos = 0;
static uint8_t memoryBandLastSeq = 0;

static bool memorySelectionHasRecord = false;
static uint8_t memorySelectionLastPos = 0;
static uint8_t memorySelectionLastSeq = 0;

static uint16_t memoryBandBase(uint8_t index) {
  return (uint16_t)(sizeof(general_set) + 2U + (uint16_t)index * BAND_RING_SIZE);
}

static uint16_t memorySelectionBase() {
  return (uint16_t)(sizeof(general_set) + 2U +
                    (uint16_t)BAND_RING_COUNT * BAND_RING_SIZE);
}

static uint8_t memoryRingReadByte(uint16_t base, uint8_t ringSize, uint8_t position) {
  return AT24C32.readByte((word)(base + (position % ringSize)));
}

static void memoryRingWriteByte(uint16_t base, uint8_t ringSize,
                                uint8_t position, uint8_t value) {
  AT24C32.writeEE((word)(base + (position % ringSize)), value);
}

// CRC-8: полином 0x07, init=0, без отражения, xorout=0.
static uint8_t memoryCrc8(const uint8_t *data, uint8_t length) {
  uint8_t crc = 0;
  while (length--) {
    crc ^= *data++;
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x07);
      else crc <<= 1;
    }
  }
  return crc;
}

// Установка и проверка CRC-8 в последнем байте записи.
static void memorySetRecordCrc(uint8_t *record, uint8_t dataLength) {
  record[dataLength] = memoryCrc8(record, dataLength);
}

static bool memoryCheckRecordCrc(const uint8_t *record, uint8_t dataLength) {
  return memoryCrc8(record, dataLength) == record[dataLength];
}

// Общий формат диапазонной записи: сигнатура, band_set, CRC-8.
static void memoryMakeBandRecord(uint8_t *record, uint8_t sequence,
                                 const band_set &settings) {
  record[0] = (uint8_t)(0xA0 | (sequence & 0x0F));

  const uint8_t *source = (const uint8_t *)&settings;
  for (uint8_t i = 0; i < sizeof(settings); i++) {
    record[i + 1] = source[i];
  }

  memorySetRecordCrc(record, BAND_RECORD_SIZE - 1);
}

// Общий формат записи выбора диапазона: сигнатура+band, sequence, CRC-8.
static void memoryMakeSelectionRecord(uint8_t *record, uint8_t selectedBand,
                                      uint8_t sequence) {
  record[0] = (uint8_t)(0xA0 | (selectedBand & 0x1F));
  record[1] = sequence;
  memorySetRecordCrc(record, BAND_LOG_RECORD_SIZE - 1);
}

static bool memorySequenceNewer4(uint8_t candidate, uint8_t current) {
  uint8_t difference = (uint8_t)((candidate - current) & 0x0F);
  return difference != 0 && difference < 8;
}

static bool memorySequenceNewer8(uint8_t candidate, uint8_t current) {
  uint8_t difference = (uint8_t)(candidate - current);
  return difference != 0 && difference < 128;
}

// Старое поле general_setting.band остаётся неизменным в основной области EEPROM.
static void memorySaveGeneralSettings() {
  uint8_t bandField = general_setting.band;
  general_setting.band = memoryGeneralBand;

  int16_t crc = 0;
  const uint8_t *address = (const uint8_t *)&general_setting;
  for (uint8_t i = 0; i < sizeof(general_setting); i++) crc += address[i];

  AT24C32.writeEE(2, general_setting);
  AT24C32.writeEE(0, (int16_t)(crc + crcmod));

  general_setting.band = bandField;
}

static void memoryLoadGeneralSettings() {
  int16_t storedCrc = 0;
  int16_t calculatedCrc = 0;

  AT24C32.readEE(0, storedCrc);
  for (uint8_t i = 0; i < sizeof(general_setting); i++) {
    calculatedCrc += AT24C32.readByte((word)(i + 2U));
  }

  if (storedCrc == (int16_t)(calculatedCrc + crcmod)) {
    AT24C32.readEE(2, general_setting);
  }

  // При пустой или повреждённой EEPROM остаются начальные значения структуры.
  memoryGeneralBand = general_setting.band;
  if (storedCrc != (int16_t)(calculatedCrc + crcmod)) memorySaveGeneralSettings();
}

// Один проход по всем возможным начальным адресам кольца текущего диапазона.
static bool memoryFindBandRecord(uint8_t targetBand, bool loadSettings,
                                 uint8_t *latestRecord) {
  const uint16_t base = memoryBandBase(targetBand);
  uint8_t record[BAND_RECORD_SIZE];
  bool found = false;
  uint8_t bestSequence = 0;
  uint8_t bestPosition = 0;

  for (uint8_t position = 0; position < BAND_RING_SIZE; position++) {
    record[0] = memoryRingReadByte(base, BAND_RING_SIZE, position);
    if ((record[0] & 0xF0) != 0xA0) continue;

    for (uint8_t i = 1; i < BAND_RECORD_SIZE; i++) {
      record[i] = memoryRingReadByte(base, BAND_RING_SIZE,
                                     (uint8_t)((position + i) % BAND_RING_SIZE));
    }

    if (!memoryCheckRecordCrc(record, BAND_RECORD_SIZE - 1)) continue;

    uint8_t sequence = (uint8_t)(record[0] & 0x0F);
    if (!found || memorySequenceNewer4(sequence, bestSequence)) {
      found = true;
      bestSequence = sequence;
      bestPosition = position;

      // При необходимости отдаём наружу полную запись в исходном формате.
      if (latestRecord) {
        for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
          latestRecord[i] = record[i];
        }
      }

      // В рабочую структуру переносим только запись с верной CRC.
      if (loadSettings) {
        uint8_t *destination = (uint8_t *)&band_setting;
        for (uint8_t i = 0; i < sizeof(band_setting); i++) {
          destination[i] = record[i + 1];
        }
      }
    }
  }

  memoryBandCacheValid = true;
  memoryCachedBand = targetBand;
  memoryBandHasRecord = found;
  memoryBandLastPos = bestPosition;
  memoryBandLastSeq = bestSequence;
  return found;
}

// Сначала пишутся 14 информационных байтов, CRC — последней.
// Затем запись перечитывается для проверки результата.
static bool memoryStoreBandRecord(uint8_t targetBand,
                                  uint8_t position,
                                  uint8_t sequence) {
  const uint16_t base = memoryBandBase(targetBand);
  uint8_t record[BAND_RECORD_SIZE];
  uint8_t verify[BAND_RECORD_SIZE];

  memoryMakeBandRecord(record, sequence, band_setting);

  for (uint8_t i = 0; i < BAND_RECORD_SIZE - 1; i++) {
    memoryRingWriteByte(base, BAND_RING_SIZE,
                        (uint8_t)((position + i) % BAND_RING_SIZE), record[i]);
  }
  memoryRingWriteByte(base, BAND_RING_SIZE,
                      (uint8_t)((position + BAND_RECORD_SIZE - 1) % BAND_RING_SIZE),
                      record[BAND_RECORD_SIZE - 1]);

  for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
    verify[i] = memoryRingReadByte(base, BAND_RING_SIZE,
                                   (uint8_t)((position + i) % BAND_RING_SIZE));
    if (verify[i] != record[i]) return false;
  }
  if (!memoryCheckRecordCrc(verify, BAND_RECORD_SIZE - 1)) return false;

  memoryBandCacheValid = true;
  memoryBandHasRecord = true;
  memoryCachedBand = targetBand;
  memoryBandLastPos = position;
  memoryBandLastSeq = (uint8_t)(sequence & 0x0F);
  return true;
}

// Однопроходный поиск последнего выбора диапазона в кольце №31.
static bool memoryFindSelectionRecord() {
  const uint16_t base = memorySelectionBase();
  uint8_t record[BAND_LOG_RECORD_SIZE];
  bool found = false;
  uint8_t bestSequence = 0;
  uint8_t bestPosition = 0;
  uint8_t bestBand = band;

  for (uint8_t position = 0; position < BAND_LOG_RING_SIZE; position++) {
    record[0] = memoryRingReadByte(base, BAND_LOG_RING_SIZE, position);
    if ((record[0] & 0xE0) != 0xA0) continue;

    uint8_t candidateBand = (uint8_t)(record[0] & 0x1F);
    if (candidateBand > max_number_of_bands) continue;

    record[1] = memoryRingReadByte(base, BAND_LOG_RING_SIZE,
                                   (uint8_t)((position + 1) % BAND_LOG_RING_SIZE));
    record[2] = memoryRingReadByte(base, BAND_LOG_RING_SIZE,
                                   (uint8_t)((position + 2) % BAND_LOG_RING_SIZE));
    if (!memoryCheckRecordCrc(record, BAND_LOG_RECORD_SIZE - 1)) continue;

    if (!found || memorySequenceNewer8(record[1], bestSequence)) {
      found = true;
      bestSequence = record[1];
      bestPosition = position;
      bestBand = candidateBand;
    }
  }

  memorySelectionHasRecord = found;
  memorySelectionLastPos = bestPosition;
  memorySelectionLastSeq = bestSequence;
  if (found) band = bestBand;
  return found;
}

// Служебная запись: сигнатура+Band, номер события, CRC последним байтом.
static bool memoryStoreSelectionRecord(uint8_t position, uint8_t sequence) {
  const uint16_t base = memorySelectionBase();
  uint8_t record[BAND_LOG_RECORD_SIZE];
  uint8_t verify[BAND_LOG_RECORD_SIZE];

  memoryMakeSelectionRecord(record, band, sequence);

  memoryRingWriteByte(base, BAND_LOG_RING_SIZE, position, record[0]);
  memoryRingWriteByte(base, BAND_LOG_RING_SIZE,
                      (uint8_t)((position + 1) % BAND_LOG_RING_SIZE), record[1]);
  memoryRingWriteByte(base, BAND_LOG_RING_SIZE,
                      (uint8_t)((position + 2) % BAND_LOG_RING_SIZE), record[2]);

  for (uint8_t i = 0; i < BAND_LOG_RECORD_SIZE; i++) {
    verify[i] = memoryRingReadByte(base, BAND_LOG_RING_SIZE,
                                   (uint8_t)((position + i) % BAND_LOG_RING_SIZE));
    if (verify[i] != record[i]) return false;
  }
  if (!memoryCheckRecordCrc(verify, BAND_LOG_RECORD_SIZE - 1)) return false;

  memorySelectionHasRecord = true;
  memorySelectionLastPos = position;
  memorySelectionLastSeq = sequence;
  return true;
}

// Одна универсальная процедура: чтение или запись выбранного набора данных.
bool memory(uint8_t command) {
  if (command == MEM_READ) {
    if (!memoryInitialized) {
      memoryLoadGeneralSettings();
      band = general_setting.band;
      if (band > max_number_of_bands) band = 0;

      // Если журнал выбора пуст, сохраняем исходный band в позиции 0.
      if (!memoryFindSelectionRecord()) memoryStoreSelectionRecord(0, 0);
      memoryInitialized = true;
    }

    if (band > max_number_of_bands) band = 0;

    // Если кольцо диапазона пустое, записываем туда текущее band_setting:
    // повторно структуру не инициализируем, наследуем прежнее поведение.
    if (!memoryFindBandRecord(band, true, NULL)) {
      return memoryStoreBandRecord(band, 0, 0);
    }
    return true;
  }

  if (command == MEM_WRITE) {
    if (!memoryInitialized) return false;

    memorySaveGeneralSettings();

    // Для Restore или смены band вне MEM_READ ищем позицию без загрузки данных.
    if (!memoryBandCacheValid || memoryCachedBand != band) {
      memoryFindBandRecord(band, false, NULL);
    }

    uint8_t bandPosition = memoryBandHasRecord
                           ? (uint8_t)((memoryBandLastPos + BAND_RECORD_SIZE) % BAND_RING_SIZE) : 0;
    uint8_t bandSequence = memoryBandHasRecord
                           ? (uint8_t)((memoryBandLastSeq + 1) & 0x0F) : 0;

    if (!memoryStoreBandRecord(band, bandPosition, bandSequence)) return false;

    uint8_t selectionPosition = memorySelectionHasRecord
                                ? (uint8_t)((memorySelectionLastPos + BAND_LOG_RECORD_SIZE) % BAND_LOG_RING_SIZE) : 0;
    uint8_t selectionSequence = memorySelectionHasRecord
                                ? (uint8_t)(memorySelectionLastSeq + 1) : 0;

    return memoryStoreSelectionRecord(selectionPosition, selectionSequence);
  }

  return false;
}


void versionprint() {
  display.clear();
  display.home();
  //display.setTextColor(WHITE);
  display.setScale(3);
  if (menu == 100) {
    display.println(F("Setup"));
    display.update();
    while (!digitalRead(myEncBtn));
  }
  else {
    display.println(ver);
    display.setScale(1);
    display.println(F(" UD0DAB 2026 год."));
    display.update();
  }
  delay(1000);
}



// Аппаратный самоконтроль на D10 (OC1B), Timer1 Fast PWM mode 15.
void monitorPwmInit() {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 0xFFFF;
  OCR1B = 0;
  TIMSK1 = 0;
  TCCR1A = _BV(WGM11) | _BV(WGM10);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10); // TOP=OCR1A, делитель 1
}

void monitorPwmSetDuty() {
  uint8_t volume = (general_setting.cwtype & CWT_VOLUME_MASK) >> 4;
  uint32_t v = volume;
  uint32_t poly = 8911UL - 152UL * v +
                  98UL * v * v - 7UL * v * v * v;
  uint16_t level = (uint16_t)(512UL +
                              (v * poly) / (5UL * (16UL - v)));

  OCR1B = (uint16_t)((((uint32_t)OCR1A + 1UL) * level) >> 15);
}

void monitorToneStart(uint16_t frequency) {
  uint32_t period = (F_CPU + (frequency / 2UL)) / frequency;
  OCR1A = (uint16_t)(period - 1UL);
  monitorPwmSetDuty();
  TCCR1A = (TCCR1A & (uint8_t)~(_BV(COM1B1) | _BV(COM1B0))) | _BV(COM1B1);
}

void monitorToneStop() {
  TCCR1A &= (uint8_t)~(_BV(COM1B1) | _BV(COM1B0));
  digitalWrite(10, LOW);
}


// Ищет следующий поддерживаемый символ. Пробелы отмечаются отдельно.
static bool cwTextFindNextSymbol(const char *text, uint16_t startPos,
                                 uint16_t &foundPos, bool &wordGap) {
  wordGap = false;

  for (uint16_t pos = startPos; text[pos] != '\0'; pos++) {
    if (text[pos] == ' ') {
      wordGap = true;
      continue;
    }

    uint8_t firstByte;
    uint8_t byteCount;
    if (morseGetCodeRange(text[pos], firstByte, byteCount)) {
      foundPos = pos;
      return true;
    }
  }

  return false;
}

// Запускает текст только если виртуальный CW полностью свободен.
// Указатель на строку сохраняется до окончания воспроизведения.
// Для строковых литералов, например cw("CQ"), срок хранения гарантирован.
void cw(const char *text) {
  if (!text || !text[0] || cwVirtualActive || cwText.phase != CW_TEXT_IDLE) return;

  uint16_t firstPos;
  bool leadingSpace;
  if (!cwTextFindNextSymbol(text, 0, firstPos, leadingSpace)) return;

  cwText.text = text;
  cwText.charPos = firstPos;
  cwText.firstByte = 0;
  cwText.byteCount = 0;
  cwText.bytePos = 0;
  cwText.pattern = 0;
  cwText.elementCount = 0;
  cwText.elementPos = 0;
  cwText.phase = CW_TEXT_START;
  cwText.loadSymbol = true;
  cwText.loadByte = true;
  cwText.breakRequested = false;
  cwText.elementStartedAt = 0;
  cwText.elementDurationMs = 0;
  cwText.nextAt = millis();

  cwVirtualActive = true;
  cwVirtualKeyDown = false;
  morsePlaying = true;
}

// Прерывает только автоматическую текстовую посылку.
// Текущая точка или тире заканчивается штатно; следующий элемент не запускается.
void cw(CwCommand command) {
  if (command != CW_BREAK || !morsePlaying ||
      cwText.phase == CW_TEXT_IDLE || cwText.phase == CW_TEXT_FINISH) return;

  if (cwText.phase == CW_TEXT_KEY_DOWN) {
    cwText.breakRequested = true;
    return;
  }

  const uint8_t wpm = (general_setting.cwWPM < 5) ? 5 : general_setting.cwWPM;
  const uint32_t dotDurationMs = 1200UL / wpm;

  cwVirtualKeyDown = false;
  cwText.breakRequested = false;
  cwText.nextAt = millis() + dotDurationMs * 7UL;
  cwText.phase = CW_TEXT_FINISH;
}

void cw() { // Формирует виртуальный CW и обслуживает секвенсор выходов
  // Текстовая посылка имеет исключительное владение CW до полного завершения.
  if (morsePlaying && cwText.phase != CW_TEXT_IDLE) {
    const uint32_t now = millis();
    const uint8_t wpm = (general_setting.cwWPM < 5) ? 5 : general_setting.cwWPM;
    const uint32_t dotDurationMs = 1200UL / wpm;

    if (cwText.phase == CW_TEXT_GAP &&
        (int32_t)(now - cwText.nextAt) >= 0) {
      cwText.phase = CW_TEXT_START;
    }

    if (cwText.phase == CW_TEXT_START) {
      bool codeReady = true;

      if (cwText.loadSymbol) {
        codeReady = morseGetCodeRange(cwText.text[cwText.charPos],
                                      cwText.firstByte, cwText.byteCount);
        cwText.bytePos = 0;
        cwText.elementPos = 0;
        cwText.loadSymbol = false;
        cwText.loadByte = true;
      }

      if (codeReady && cwText.loadByte) {
        const uint8_t code = morseReadCodeByte(cwText.firstByte + cwText.bytePos);
        cwText.elementCount = code >> 5;
        cwText.pattern = code & 0x1F;
        cwText.elementPos = 0;
        cwText.loadByte = false;

        if (!cwText.elementCount || cwText.elementCount > 5) codeReady = false;
      }

      if (codeReady) {
        const bool dash = (cwText.pattern & (0x10 >> cwText.elementPos)) != 0;
        cwVirtualKeyDown = true;
        cwText.elementStartedAt = now;
        cwText.elementDurationMs = dash ? (dotDurationMs * 3UL) : dotDurationMs;
        cwText.phase = CW_TEXT_KEY_DOWN;
      }
      else {
        cwVirtualKeyDown = false;
        cwText.phase = CW_TEXT_FINISH;
        cwText.nextAt = now;
      }
    }
    else if (cwText.phase == CW_TEXT_KEY_DOWN &&
             (now - cwText.elementStartedAt) >= cwText.elementDurationMs) {
      cwVirtualKeyDown = false;

      if (cwText.breakRequested) {
        cwText.breakRequested = false;
        cwText.nextAt = now + dotDurationMs * 7UL;
        cwText.phase = CW_TEXT_FINISH;
      }
      // Внутри одного кода и между фрагментами длинного знака — 1T.
      else if ((cwText.elementPos + 1U) < cwText.elementCount) {
        cwText.elementPos++;
        cwText.nextAt = now + dotDurationMs;
        cwText.phase = CW_TEXT_GAP;
      }
      else if ((cwText.bytePos + 1U) < cwText.byteCount) {
        cwText.bytePos++;
        cwText.elementPos = 0;
        cwText.loadByte = true;
        cwText.nextAt = now + dotDurationMs;
        cwText.phase = CW_TEXT_GAP;
      }
      else {
        // Закончили символ: между буквами 3T, между словами 7T.
        uint16_t nextPos;
        bool wordGap;
        if (cwTextFindNextSymbol(cwText.text, cwText.charPos + 1U,
                                 nextPos, wordGap)) {
          cwText.charPos = nextPos;
          cwText.loadSymbol = true;
          cwText.loadByte = true;
          cwText.bytePos = 0;
          cwText.elementPos = 0;
          cwText.nextAt = now + dotDurationMs * (wordGap ? 7UL : 3UL);
          cwText.phase = CW_TEXT_GAP;
        }
        else {
          // После последнего символа оставляем 7T до освобождения CW.
          cwText.nextAt = now + dotDurationMs * 7UL;
          cwText.phase = CW_TEXT_FINISH;
        }
      }
    }
    else if (cwText.phase == CW_TEXT_FINISH &&
             (int32_t)(now - cwText.nextAt) >= 0) {
      cwVirtualKeyDown = false;
      cwVirtualActive = false;
      morsePlaying = false;
      cwText = {};
    }

    cwsequencer();
    return;
  }

  if (ptten) {
    cwsequencer();
    return;
  }

  // BUG: прежняя логика обычного вертикального ключа.
  // Сохранена исходная фильтрация; результат задаётся виртуальными состояниями.
  if (!(general_setting.cwtype & CWT_PADDLE)) {
    if (!menu && !morsePlaying && !digitalRead (dotpin)) { // BUG доступен только в меню 0 и вне автопередачи
      cwkeycount++;
    }
    else {
      cwkeycount = 0;
      if (cwVirtualActive && !morsePlaying) {
        if (cwVirtualKeyDown) {
          cwkeyreleasetimer = millis();
          cwVirtualKeyDown = false;
          previousdsp = millis() - screenstep;
        }
        if (!cwVirtualKeyDown &&
            ((millis() - cwkeyreleasetimer) >= (general_setting.cwdelay * 10UL))) {
          cwVirtualActive = false;
        }
      }
    }

    if (cwkeycount > CW_DEBOUNCE_COUNT) {
      cwkeycount = CW_DEBOUNCE_COUNT;

      if (!cwVirtualKeyDown) {
        cwVirtualActive = true;
        cwVirtualKeyDown = true;
      }
    }
    cwsequencer();
    return;
  }

  // Paddle: двухрычажный Iambic Keyer.
  // Вся память элементов и последовательность посылок находятся здесь,
  // в той же cw(), что и обработка обычного ключа.
  const uint32_t now = millis();
  const bool paddleReverse = (general_setting.cwtype & CWT_REVERSE) != 0;
  if (general_setting.cwWPM < 5) {
    general_setting.cwWPM = 5;
    actenc = now;
    actencf = true;
  }

  // Во время активного элемента Paddle откладываем периодическое обновление дисплея.
  if (cwVirtualKeyDown) previousdsp = now;
  const uint32_t dotDurationMs = 1200UL / general_setting.cwWPM;

  static bool dotStable = false;
  static bool dashStable = false;
  static uint8_t dotKeyCount = 0;
  static uint8_t dashKeyCount = 0;
  static uint32_t dotReleaseAt = 0;
  static uint32_t dashReleaseAt = 0;

  static bool dotMemory = false;
  static bool dashMemory = false;
  static bool squeezeWasActive = false;
  static bool bExtraPending = false;
  static bool bExtraIsDash = false;

  static bool elementActive = false;
  static uint32_t elementStartedAt = 0;
  static uint32_t elementDurationMs = 0;
  static uint32_t lastElementEnd = 0;
  static bool haveElementEnd = false;

  static bool lastElementIsDash = false;
  static bool haveLastElement = false;

  // Антидребезг DOT: нажатие подтверждается счётчиком, отпускание принимается сразу.
  if (!menu && !morsePlaying && !digitalRead(dotpin)) {
    dotKeyCount++;
    if (dotKeyCount > CW_DEBOUNCE_COUNT) {
      dotKeyCount = CW_DEBOUNCE_COUNT;
      if (!dotStable) {
        dotStable = true;
        if (paddleReverse) dashMemory = true;
        else dotMemory = true;
      }
    }
  }
  else {
    dotKeyCount = 0;
    if (dotStable) {
      dotStable = false;
      dotReleaseAt = now;
    }
  }

  // Антидребезг DASH: нажатие подтверждается счётчиком, отпускание принимается сразу.
  if (!menu && !morsePlaying && !digitalRead(dashpin)) {
    dashKeyCount++;
    if (dashKeyCount > CW_DEBOUNCE_COUNT) {
      dashKeyCount = CW_DEBOUNCE_COUNT;
      if (!dashStable) {
        dashStable = true;
        if (paddleReverse) dotMemory = true;
        else dashMemory = true;
      }
    }
  }
  else {
    dashKeyCount = 0;
    if (dashStable) {
      dashStable = false;
      dashReleaseAt = now;
    }
  }

  // Фиксируем факт одновременного нажатия обоих рычагов.
  if (dotStable && dashStable) {
    squeezeWasActive = true;
  }

  // Оба рычага отпущены после squeeze.
  // Конец squeeze — более позднее из двух подтверждённых отпусканий.
  // Для проверки используем время начала отпускания, а не момент завершения
  // debounce: фильтр не должен переносить событие в следующий интервал.
  if (squeezeWasActive && !dotStable && !dashStable) {
    dotMemory = false;
    dashMemory = false;
    if (general_setting.cwtype & CWT_IAMBIC_B) {
      const uint32_t squeezeReleaseAt =
        ((int32_t)(dotReleaseAt - dashReleaseAt) > 0)
          ? dotReleaseAt
          : dashReleaseAt;
      const int32_t releaseFromElementStart =
        (int32_t)(squeezeReleaseAt - elementStartedAt);

      if (haveLastElement && releaseFromElementStart >= 0 &&
          (uint32_t)releaseFromElementStart < elementDurationMs) {
        bExtraPending = true;
        bExtraIsDash = !lastElementIsDash;
      }
    }
    squeezeWasActive = false;
  }

  // Завершение текущей точки или тире.
  if (elementActive && (now - elementStartedAt) >= elementDurationMs) {
    elementActive = false;
    cwVirtualKeyDown = false;
    lastElementEnd = now;
    haveElementEnd = true;
    cwkeyreleasetimer = now;
    previousdsp = millis() - screenstep;
  }

  // Если сейчас межэлементная пауза завершилась, выбираем следующий элемент.
  if (!elementActive) {
    const bool dotRequested = (paddleReverse ? dashStable : dotStable) || dotMemory;
    const bool dashRequested = (paddleReverse ? dotStable : dashStable) || dashMemory;
    const bool interElementReady =
      !haveElementEnd || ((now - lastElementEnd) >= dotDurationMs);

    if (interElementReady) {
      bool sendElement = false;
      bool nextIsDash = false;

      // Специальный завершающий элемент Iambic B имеет приоритет.
      if (bExtraPending) {
        nextIsDash = bExtraIsDash;
        bExtraPending = false;
        sendElement = true;
      }
      else if (dotRequested && dashRequested) {
        // При двух активных запросах чередуем элементы.
        // Если это первая посылка после простоя, начинаем с точки.
        nextIsDash = haveLastElement ? !lastElementIsDash : false;
        sendElement = true;
      }
      else if (dotRequested) {
        nextIsDash = false;
        sendElement = true;
      }
      else if (dashRequested) {
        nextIsDash = true;
        sendElement = true;
      }

      if (sendElement) {
        if (nextIsDash) dashMemory = false;
        else dotMemory = false;

        elementDurationMs = nextIsDash ? (dotDurationMs * 3UL) : dotDurationMs;
        elementStartedAt = now;
        elementActive = true;

        lastElementIsDash = nextIsDash;
        haveLastElement = true;

        cwVirtualActive = true;
        cwVirtualKeyDown = true;
        previousdsp = now;
      }
    }

    // Завершаем CW-сеанс только когда нет активных и запомненных элементов.
    // При эфирной маршрутизации секвенсор удерживает TX-инжектор между посылками и в течение cwdelay.
    const bool pendingElement =
      dotStable || dashStable || dotMemory || dashMemory || bExtraPending;

    if (!elementActive && !pendingElement && cwVirtualActive &&
        ((now - cwkeyreleasetimer) >= (general_setting.cwdelay * 10UL))) {
      cwVirtualActive = false;
      haveLastElement = false;
      haveElementEnd = false;
      squeezeWasActive = false;
    }
  }

  cwsequencer();
}


// Секвенсор — единственное место, где виртуальный CW связывается с аппаратными выходами.
void cwsequencer() {
  const bool txRoute =
    cwVirtualActive && !menu && (general_setting.cwtype & CWT_TX_ENABLE);

  const bool monitorRoute =
    cwVirtualActive && (!menu || (morsePlaying && (menu == 25 || menu == 31)));

  // Эфирный выход. Старые флаги остаются интерфейсом для vfosetup(),
  // bpfset() и rxtxcontrol(), но теперь выставляются только здесь.
  if (txRoute) {
    if (!cwtxen || cwkeydown != cwVirtualKeyDown || !state) {
      cwtxen = true;
      cwkeydown = cwVirtualKeyDown;
      state = true;
      vfosetup();
    }
  }
  else if (cwtxen || cwkeydown) {
    cwtxen = false;
    cwkeydown = false;
    state = false;
    vfosetup();
  }

  // Самоконтроль не зависит от cwtxen и состояния радиопередатчика.
  const bool monitorKeyDown = monitorRoute && cwVirtualKeyDown;
  if (monitorKeyDown && !cwsemitoneen) {
    monitorToneStart((uint16_t)(general_setting.cwtone * 10UL));
    cwsemitoneen = true;
  }
  else if (!monitorKeyDown && cwsemitoneen) {
    monitorToneStop();
    cwsemitoneen = false;
  }
}

void pttsensor() {
  if (!cwVirtualActive) {              // Если нет активного виртуального CW-сеанса
    if (menu <= 3 && !digitalRead (pttpin)) { // Физический PTT принимается только в меню 0–3
      pttcount++;                     // увеличить счетчик PTT на 1
    }
    else {                            // Если нет контакта PTT
      pttcount = 0;                   // Сбросить счетчик
      if (ptten) {                       // Если на передаче
        if (pttdown) {                   // и PTT был нажат
          pttreleasetimer = millis();
          pttdown = false;
        }

        if (!pttdown && (millis() - pttreleasetimer >= pttdelay)) {
          ptten = false;
          if (antTuneActive) {
            monitorToneStop();
            delay(100);
            antTuneActive = false;
            bpfset();
          }
          vfosetup();
          state = false;
        }
      }
    }

    if (pttcount > 10) {
      pttcount = 10;
      if (!pttdown) pttdown = true;
      if (!ptten) {
        ptten = true;

        if (menu > 0 && menu <= 3) { // PTT из быстрого меню: настройка антенны
          menu = 0;
          delay(100);
          antTuneActive = true;
          digitalWrite(rxenpin, HIGH);
          vfosetup();
          monitorToneStart(ANT_TUNE_SHIFT_HZ);
        }
        else {
          vfosetup();
        }
        state = true;
      }
    }
  }
}
void rxtxcontrol() {
  if (!txen && ((state && (!cwtxen || (general_setting.cwtype & CWT_TX_ENABLE))) || catPttRequest)) {
    digitalWrite(txenpin, HIGH);
  }
  if (txen && !state && !catPttRequest) {
    digitalWrite(txenpin, LOW);
    digitalWrite(rxenpin, LOW);
  }
}

void bpfset() {
  //if (!bpfUpdate) {
  byteToSend = 0;
  bpf_set = 0;
  unsigned int bpf_freq = band_setting.vfo_freq / 100000;
  if (bpf_freq >= general_setting.b1) bpf_set = 1;
  if (bpf_freq >= general_setting.b2) bpf_set = 2;
  if (bpf_freq >= general_setting.b3) bpf_set = 3;
  if (bpf_freq >= general_setting.b4) bpf_set = 4;
  bitSet(byteToSend, bpf_set); // Установка нужного бита управления ДПФ
  if (txen && general_setting.PowerDoubler && !antTuneActive) bitSet(byteToSend, 5); //Установка разрешения работы удвоителя
  if (general_setting.ALC_RX)bitSet(byteToSend, 6); //Установка разрешения работы АРУ
  //if (cwkeydown) bitSet(byteToSend, 7); // Включение CW-инжектора BFO
  if (antTuneActive || (cwtxen && (general_setting.cwtype & CWT_TX_ENABLE))) bitSet(byteToSend, 7); // CW-инжектор при CW TX и настройке антенны
  digitalWrite(latchPin, LOW);
  shiftOut(dataPin, clockPin, MSBFIRST, byteToSend);
  digitalWrite(latchPin, HIGH);
  //bpfUpdate = true;
  //}
}

// Адрес начала выбранного слота внутренней EEPROM.
static uint16_t backupSlotBase(uint8_t slot) {
  return (uint16_t)((slot - 1U) * BackupMap::SlotSize);
}

static bool backupSlotNumberValid(uint8_t slot) {
  return slot == 1 || slot == 2;
}

static bool backupInternalEepromAvailable() {
  return EEPROM.length() >= BackupMap::TotalSize;
}

static void backupWriteByte(uint16_t address, uint8_t value) {
  EEPROM.update(address, value);
}

static uint8_t backupReadByte(uint16_t address) {
  return EEPROM.read(address);
}

// CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin/refout=false, xorout=0.
static uint16_t backupCalculateCrc16(uint16_t base, uint16_t length) {
  uint16_t crc = 0xFFFF;

  for (uint16_t i = 0; i < length; i++) {
    crc ^= (uint16_t)backupReadByte((uint16_t)(base + i)) << 8;

    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else crc <<= 1;
    }
  }

  return crc;
}

static bool backupRecordIsEmpty(const uint8_t *record) {
  for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
    if (record[i] != 0xFF) return false;
  }
  return true;
}

static void backupReadBandRecord(uint16_t slotBase, uint8_t index,
                                 uint8_t *record) {
  const uint16_t address = (uint16_t)(slotBase + BackupMap::RingDataOffset +
                                      (uint16_t)index * BAND_RECORD_SIZE);
  for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
    record[i] = backupReadByte((uint16_t)(address + i));
  }
}

static void backupWriteBandRecord(uint16_t slotBase, uint8_t index,
                                  const uint8_t *record) {
  const uint16_t address = (uint16_t)(slotBase + BackupMap::RingDataOffset +
                                      (uint16_t)index * BAND_RECORD_SIZE);
  for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
    backupWriteByte((uint16_t)(address + i), record[i]);
  }
}

// Проверяем, что всё кольцо действительно пустое, а не просто не содержит
// ни одной записи с правильной CRC.
static bool backupBandRingIsErased(uint8_t targetBand) {
  const uint16_t base = memoryBandBase(targetBand);

  for (uint8_t position = 0; position < BAND_RING_SIZE; position++) {
    if (memoryRingReadByte(base, BAND_RING_SIZE, position) != 0xFF) return false;
  }
  return true;
}

static void backupRestoreActiveBandCache(uint8_t activeBand, bool hasRecord,
    uint8_t lastPosition,
    uint8_t lastSequence) {
  memoryBandCacheValid = true;
  memoryBandHasRecord = hasRecord;
  memoryCachedBand = activeBand;
  memoryBandLastPos = lastPosition;
  memoryBandLastSeq = lastSequence;
}

static uint16_t backupGeneralChecksum(const general_set &settings) {
  int16_t sum = 0;
  const uint8_t *data = (const uint8_t *)&settings;

  for (uint8_t i = 0; i < sizeof(settings); i++) sum += data[i];

  return (uint16_t)(sum + crcmod);
}

// Проверка только выбранного слота. Внешняя AT24C32 здесь не затрагивается.
static bool backupValidateSlot(uint8_t slot) {
  if (!backupSlotNumberValid(slot) || !backupInternalEepromAvailable()) return false;

  const uint16_t base = backupSlotBase(slot);

  if (backupReadByte((uint16_t)(base + BackupMap::MetaOffset)) != BackupMap::Signature) return false;
  if (backupReadByte((uint16_t)(base + BackupMap::MetaOffset + 1U)) != BackupMap::FormatVersion) return false;
  if (backupReadByte((uint16_t)(base + BackupMap::MetaOffset + 2U)) != slot) return false;
  if (backupReadByte((uint16_t)(base + BackupMap::CommitOffset)) != BackupMap::CommitMarker) return false;

  const uint16_t storedCrc =
    (uint16_t)backupReadByte((uint16_t)(base + BackupMap::CrcOffset)) |
    ((uint16_t)backupReadByte((uint16_t)(base + BackupMap::CrcOffset + 1U)) << 8);

  if (backupCalculateCrc16(base, BackupMap::CrcLength) != storedCrc) return false;

  const uint8_t numberOfBands = backupReadByte((uint16_t)(base + BackupMap::GeneralOffset + 2U));
  const uint8_t selectedBand = backupReadByte((uint16_t)(base + BackupMap::SelectedBandOffset));

  if (numberOfBands > max_number_of_bands) return false;
  if (selectedBand > numberOfBands) return false;

  uint8_t record[BAND_RECORD_SIZE];

  for (uint8_t index = 0; index < BAND_RING_COUNT; index++) {
    backupReadBandRecord(base, index, record);
    if (backupRecordIsEmpty(record)) continue;

    if ((record[0] & 0xF0) != 0xA0) return false;
    if (!memoryCheckRecordCrc(record, BAND_RECORD_SIZE - 1)) return false;
  }

  return true;
}

// Единый четырёхстрочный журнал для Backup и Restore.
// Храним только указатели на строки в PROGMEM (F()), сами тексты не копируем в RAM.
static void backupRestoreLogLine(const __FlashStringHelper *message,
                                 bool resetLog = false) {
  static const __FlashStringHelper *lines[4] = {NULL, NULL, NULL, NULL};
  static uint8_t lineCount = 0;

  if (resetLog) {
    for (uint8_t i = 0; i < 4; i++) lines[i] = NULL;
    lineCount = 0;
  }

  if (lineCount < 4) {
    lines[lineCount++] = message;
  } else {
    for (uint8_t i = 0; i < 3; i++) lines[i] = lines[i + 1];
    lines[3] = message;
  }

  display.setScale(1);
  display.clear();

  for (uint8_t i = 0; i < lineCount; i++) {
    display.setCursorXY(0, (int)i * 8);
    display.print(lines[i]);
  }

  display.update();
}

// Создаёт полный образ в указанном слоте. В AT24C32 выполняются только чтения.
void backup(uint8_t slot) {
  backupRestoreLogLine(F("Резерв.."), true);

  if (!backupSlotNumberValid(slot) || !backupInternalEepromAvailable()) {
    backupRestoreLogLine(F("Ошибка слота"));
    delay(1000);
    menu = 0;
    return;
  }

  // Фиксируем RAM-состояние до сканирования остальных диапазонов.
  const general_set savedGeneral = general_setting;
  const band_set savedActiveSettings = band_setting;
  const uint8_t savedBand = band;

  if (savedGeneral.number_of_bands > max_number_of_bands ||
      savedBand > savedGeneral.number_of_bands) {
    backupRestoreLogLine(F("Ошибка настроек"));
    delay(1000);
    menu = 0;
    return;
  }

  // Запоминаем последнюю запись активного кольца. Для снимка из RAM
  // номер последовательности будет следующим, но само кольцо не меняем.
  const bool activeHasRecord = memoryFindBandRecord(savedBand, false, NULL);
  const uint8_t activeLastPosition = memoryBandLastPos;
  const uint8_t activeLastSequence = memoryBandLastSeq;

  bool ringsValid = true;

  if (!activeHasRecord && !backupBandRingIsErased(savedBand)) ringsValid = false;

  // Предварительно убеждаемся, что остальные кольца либо содержат
  // корректную запись, либо действительно полностью пусты.
  for (uint8_t index = 0; index < BAND_RING_COUNT; index++) {
    if (index == savedBand) continue;

    if (!memoryFindBandRecord(index, false, NULL) && !backupBandRingIsErased(index)) {
      ringsValid = false;
      break;
    }
  }

  backupRestoreActiveBandCache(savedBand, activeHasRecord,
                               activeLastPosition, activeLastSequence);

  if (!ringsValid) {
    backupRestoreLogLine(F("Ошибка памяти AT24C32"));
    delay(1000);
    menu = 0;
    return;
  }

  const uint16_t base = backupSlotBase(slot);

  // Сначала делаем выбранный слот недействительным. Маркер 0xA5
  // будет записан последним, после данных и CRC16.
  backupWriteByte((uint16_t)(base + BackupMap::CommitOffset), 0x00);

  // Общие настройки копируются прямо из RAM без изменения поля band.
  const uint8_t *generalBytes = (const uint8_t *)&savedGeneral;
  for (uint8_t i = 0; i < sizeof(savedGeneral); i++) {
    backupWriteByte((uint16_t)(base + i), generalBytes[i]);
  }

  backupWriteByte((uint16_t)(base + BackupMap::SelectedBandOffset), savedBand);

  uint8_t record[BAND_RECORD_SIZE];

  for (uint8_t index = 0; index < BAND_RING_COUNT; index++) {
    if (index == savedBand) {
      const uint8_t sequence = activeHasRecord
                               ? (uint8_t)((activeLastSequence + 1U) & 0x0F)
                               : 0;
      memoryMakeBandRecord(record, sequence, savedActiveSettings);
    }
    else if (!memoryFindBandRecord(index, false, record)) {
      // Повторно убеждаемся, что кольцо не повреждено.
      if (!backupBandRingIsErased(index)) {
        backupRestoreActiveBandCache(savedBand, activeHasRecord,
                                     activeLastPosition, activeLastSequence);
        backupRestoreLogLine(F("Ошибка памяти AT24C32"));
        delay(1000);
        backupWriteByte((uint16_t)(base + BackupMap::CommitOffset), 0x00);
        menu = 0;
        return;
      }
      for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) record[i] = 0xFF;
    }

    backupWriteBandRecord(base, index, record);
  }

  backupRestoreActiveBandCache(savedBand, activeHasRecord,
                               activeLastPosition, activeLastSequence);

  // Служебные поля образа. Маркер завершения пока не записываем.
  backupWriteByte((uint16_t)(base + BackupMap::MetaOffset), BackupMap::Signature);
  backupWriteByte((uint16_t)(base + BackupMap::MetaOffset + 1U), BackupMap::FormatVersion);
  backupWriteByte((uint16_t)(base + BackupMap::MetaOffset + 2U), slot);

  const uint16_t crc = backupCalculateCrc16(base, BackupMap::CrcLength);
  backupWriteByte((uint16_t)(base + BackupMap::CrcOffset), (uint8_t)(crc & 0xFF));
  backupWriteByte((uint16_t)(base + BackupMap::CrcOffset + 1U), (uint8_t)(crc >> 8));

  // Последняя операция формирования слота — маркер готовности.
  backupWriteByte((uint16_t)(base + BackupMap::CommitOffset), BackupMap::CommitMarker);

  if (!backupValidateSlot(slot)) {
    backupWriteByte((uint16_t)(base + BackupMap::CommitOffset), 0x00);
    backupRestoreLogLine(F("Ошибка бекапа"));
    delay(1000);
    menu = 0;
    return;
  }

  backupRestoreLogLine(F("Готово"));
  delay(1000);

  // Возвращаемся на главный экран и запускаем штатное отложенное сохранение.
  menu = 0;
  actencf = true;
  actenc = millis();
}

static bool backupVerifyRestoredImage(uint16_t slotBase,
                                      const general_set &restoredGeneral,
                                      uint8_t restoredBand) {
  const uint16_t generalChecksum = backupGeneralChecksum(restoredGeneral);

  if (AT24C32.readByte(0) != (uint8_t)(generalChecksum & 0xFF)) return false;
  if (AT24C32.readByte(1) != (uint8_t)(generalChecksum >> 8)) return false;

  const uint8_t *generalBytes = (const uint8_t *)&restoredGeneral;
  for (uint8_t i = 0; i < sizeof(restoredGeneral); i++) {
    if (AT24C32.readByte((word)(i + 2U)) != generalBytes[i]) return false;
  }

  uint8_t expectedRecord[BAND_RECORD_SIZE];
  uint8_t verifyRecord[BAND_RECORD_SIZE];

  // Проверяем все 128 байт каждого кольца, а не только его запись.
  for (uint8_t index = 0; index < BAND_RING_COUNT; index++) {
    backupReadBandRecord(slotBase, index, expectedRecord);
    const bool empty = backupRecordIsEmpty(expectedRecord);
    const uint16_t ringBase = memoryBandBase(index);

    for (uint8_t position = 0; position < BAND_RING_SIZE; position++) {
      const uint8_t expected = (!empty && position < BAND_RECORD_SIZE)
                               ? expectedRecord[position]
                               : 0xFF;
      const uint8_t actual = AT24C32.readByte((word)(ringBase + position));

      if (actual != expected) return false;
      if (position < BAND_RECORD_SIZE) verifyRecord[position] = actual;
    }

    if (!empty &&
        ((verifyRecord[0] & 0xF0) != 0xA0 ||
         !memoryCheckRecordCrc(verifyRecord, BAND_RECORD_SIZE - 1))) {
      return false;
    }
  }

  // В служебном кольце должна остаться только одна запись выбора диапазона.
  uint8_t selectionRecord[BAND_LOG_RECORD_SIZE];
  memoryMakeSelectionRecord(selectionRecord, restoredBand, 0);

  const uint16_t selectionBase = memorySelectionBase();
  for (uint8_t position = 0; position < BAND_LOG_RING_SIZE; position++) {
    const uint8_t expected = (position < BAND_LOG_RECORD_SIZE)
                             ? selectionRecord[position]
                             : 0xFF;
    const uint8_t actual = AT24C32.readByte((word)(selectionBase + position));
    if (actual != expected) return false;
  }

  return memoryCheckRecordCrc(selectionRecord, BAND_LOG_RECORD_SIZE - 1);
}

static void restoreHalt(const __FlashStringHelper *message) {
  backupRestoreLogLine(message);
  while (1) {
    // Не запускаем трансивер с непроверенными или неполностью восстановленными данными.
  }
}

// Восстанавливает только явно выбранный слот. При любой ошибке проверки образа
// внешняя AT24C32 остаётся нетронутой.
void restore(uint8_t slot) {
  backupRestoreLogLine(F("Проверка бекапа"), true);

  if (!backupSlotNumberValid(slot)) restoreHalt(F("Неверный номер слота"));
  if (!backupValidateSlot(slot)) restoreHalt(F("Бекап повреждён"));

  const uint16_t base = backupSlotBase(slot);

  // Только после полной проверки выбранного образа разрешается стирание.
  backupRestoreLogLine(F("Стирание AT24C32"));

  for (uint16_t address = 0; address < 4096U; address++) {
    AT24C32.writeEE((word)address, (byte)0xFF);

    // Читаем каждый байт сразу после его записи.
    if (AT24C32.readByte((word)address) != 0xFF) {
      restoreHalt(F("Замените AT24C32"));
    }
  }

  backupRestoreLogLine(F("Запись настроек"));

  general_set restoredGeneral;
  EEPROM.get((uint16_t)(base + BackupMap::GeneralOffset), restoredGeneral);

  const uint8_t restoredBand = backupReadByte((uint16_t)(base + BackupMap::SelectedBandOffset));
  const uint16_t generalChecksum = backupGeneralChecksum(restoredGeneral);

  // Сохраняем прежнюю раскладку: CRC в 0..1, структура в 2..39.
  AT24C32.writeEE(2, restoredGeneral);
  AT24C32.writeEE(0, (int16_t)generalChecksum);

  // В каждое непустое кольцо переносим единственную сохранённую 15-байтовую
  // запись с позиции 0, не меняя её сигнатуру, последовательность и CRC-8.
  uint8_t record[BAND_RECORD_SIZE];

  for (uint8_t index = 0; index < BAND_RING_COUNT; index++) {
    backupReadBandRecord(base, index, record);
    if (!backupRecordIsEmpty(record)) {
      const uint16_t ringBase = memoryBandBase(index);
      for (uint8_t i = 0; i < BAND_RECORD_SIZE; i++) {
        AT24C32.writeEE((word)(ringBase + i), record[i]);
      }
    }
  }

  // Восстанавливаем выбранный диапазон одной штатной записью журнала.
  uint8_t selectionRecord[BAND_LOG_RECORD_SIZE];
  memoryMakeSelectionRecord(selectionRecord, restoredBand, 0);

  const uint16_t selectionBase = memorySelectionBase();
  for (uint8_t i = 0; i < BAND_LOG_RECORD_SIZE; i++) {
    AT24C32.writeEE((word)(selectionBase + i), selectionRecord[i]);
  }

  backupRestoreLogLine(F("Проверка записи"));

  if (!backupVerifyRestoredImage(base, restoredGeneral, restoredBand)) {
    restoreHalt(F("Ошибка проверки"));
  }

  backupRestoreLogLine(F("Восстановлено"));
  delay(1000);

  // После успешной проверки — обязательная перезагрузка, как в исходной версии.
  asm volatile("jmp 0x00");
}

void drawIcon8x8(byte index) {
  size_t s = sizeof icons_8x8[index];//можна так, а можна просто 8
  for (unsigned int i = 0; i < s; i++) {
    display.drawByte(pgm_read_byte(&(icons_8x8[index][i])));
  }
}
