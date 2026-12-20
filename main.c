//*****************************************************************************
// ファイル名:       main.c
// 対象マイコン:     RP2040 (Raspberry Pi Pico)
// 説明:            Vacuum Gauge (DC電圧計 10PLC積分, 圧力換算表示)
// 制作者:          yoshikiyo
// 最終更新日:      2026年12月17日
//*****************************************************************************

//=============================================================================
// インクルードファイル
//=============================================================================
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "pico/bootrom.h"
#include "hardware/flash.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "LcdControl.h"

//=============================================================================
// 定数定義
//=============================================================================
// GPIOピン (LCDのピンはLcdControl.hで定義)
#define SPI_PORT            spi0
#define PIN_SPI_RX          20             // SPI0 RX  (J1 SDO)
#define PIN_SPI_CS          21             // SPI0 CS  (J1 /CS)
#define PIN_SPI_SCK         22             // SPI0 SCK (J1 SCK)
#define PIN_SPI_TX          19             // SPI0 TX  (J1 SDI)
#define PIN_IRQ_MDAT        18             // J1 /IRQ/MDAT
#define PIN_MCLK            17             // J1 MCLK (PWMでクロック供給)
#define PIN_BUSY            16             // J4 BUSY (R1で3.3Vにプルアップ)

#define SPI_BAUDRATE        (10 * 1000 * 1000) // SPIクロック 10MHz (実際は clk_peri/12 = 9.6MHz)

// MCP3564R コマンドバイト: [7:6]デバイスアドレス [5:2]レジスタ/ファストコマンド [1:0]種別
#define MCP3564_DEV_ADDR        0x01           // デバイスアドレス (MCP3564RT-E/ST は 01)
#define MCP3564_CMD_FAST        0x00           // ファストコマンド
#define MCP3564_CMD_SREAD       0x01           // スタティックリード
#define MCP3564_CMD_IWRITE      0x02           // インクリメンタルライト
#define MCP3564_CMD(addr, type) ((uint8_t)((MCP3564_DEV_ADDR << 6) | (((addr) & 0x0F) << 2) | (type)))

// ファストコマンド
#define MCP3564_FAST_CONV_START 0x0A           // 変換開始/再開
#define MCP3564_FAST_RESET      0x0E           // デバイスフルリセット

// レジスタアドレス
#define MCP3564_REG_ADCDATA     0x00
#define MCP3564_REG_CONFIG0     0x01
#define MCP3564_REG_CONFIG1     0x02
#define MCP3564_REG_CONFIG2     0x03
#define MCP3564_REG_CONFIG3     0x04
#define MCP3564_REG_IRQ         0x05
#define MCP3564_REG_MUX         0x06

// ステータスバイト (コマンド送信中にSDOから出力される)
#define MCP3564_STATUS_DR       0x04           // DR_STATUS (0 = 新しい変換データあり)

// レジスタ設定値
// CONFIG0: 内部Vref有効, 外部クロック(MCLKピン), 電流源なし, 変換モード
#define MCP3564_CONFIG0_VAL     0xC3
// CONFIG1: [7:6]PRE, [5:2]OSR
#define MCP3564_CONFIG1_PRE_SHIFT  6
#define MCP3564_CONFIG1_OSR_SHIFT  2
// CONFIG2: BOOST 1x, GAIN 1x, AZ_MUX無効, AZ_REF有効
#define MCP3564_CONFIG2_VAL     0x8B
// CONFIG3: 連続変換, 32bitフォーマット(符号拡張+24bitデータ), CRC無効, オフセット/ゲイン補正無効
#define MCP3564_CONFIG3_VAL     0xE0
// IRQ: /IRQ出力, 非アクティブ時High(プッシュプル), ファストコマンド有効, 変換開始割り込み無効
#define MCP3564_IRQ_VAL         0x06
// MUX: VIN+ = CH0, VIN- = CH1 (差動)
#define MCP3564_MUX_VAL         0x01

#define ADC_VREF            2.4            // 内部基準電圧 [V]
#define ADC_FULL_SCALE      8388608.0      // 2^23 (24bit 符号付き)
#define ADC_PGA_GAIN        1.0            // PGAゲイン (CONFIG2 の GAIN 1x)
#define ADC_CODE_MAX        8388607        // 正側飽和コード (0x7FFFFF)
#define ADC_CODE_MIN        (-8388608)     // 負側飽和コード (0x800000)

// 入力アンプ: J1 → R1/R2分圧 → U2Bバッファ → U4A/U4Bで差動化 (CH0 = Vin+Vcom, CH1 = Vcom-Vin)
// ADC差動入力 = 入力電圧 × R2/(R1+R2) × 2 → 入力電圧 = ADC差動入力 × 5.5 (ADC 2.4Vで入力13.2V, ±12Vレンジ)
#define INPUT_R1            1000000.0      // 入力分圧抵抗 上側 R1 [Ω]
#define INPUT_R2            100000.0       // 入力分圧抵抗 下側 R2 [Ω]
#define INPUT_DIFF_GAIN     2.0            // シングルエンド→差動変換のゲイン (U4A/U4B)
#define INPUT_SCALE         ((INPUT_R1 + INPUT_R2) / INPUT_R2 / INPUT_DIFF_GAIN)

// クロック設定
// サンプリング周波数 = MCLK / (4 * PRE * OSR), MCLK = システムクロック / PWM周期
// 1PLCのサンプル数を50Hz/60Hzとも整数にするため、サンプリング周波数を300Hzの倍数にする
//   115.2MHz (VCO 1152MHz / 5 / 2) / 15 = MCLK 7.68MHz
//   7.68MHz / (4 * 1 * 128) = 15000Hz → 50Hz: 300サンプル/PLC, 60Hz: 250サンプル/PLC
#define SYS_CLOCK_KHZ       115200         // システムクロック [kHz]
#define ADC_MCLK_PERIOD     15             // MCLKのPWM周期 (システムクロック数)
#define ADC_PRE             1              // プリスケーラ
#define ADC_PRE_CODE        0              // CONFIG1 PREビット (1/1)
#define ADC_OSR             128            // オーバーサンプリング比
#define ADC_OSR_CODE        2              // CONFIG1 OSRビット (128)
#define ADC_SAMPLE_RATE     15000          // サンプリング周波数 [Hz]
#define ADC_MCLK_HZ         (SYS_CLOCK_KHZ * 1000 / ADC_MCLK_PERIOD)

_Static_assert(SYS_CLOCK_KHZ * 1000 % ADC_MCLK_PERIOD == 0, "MCLK must be an integer frequency");
_Static_assert(ADC_MCLK_HZ % (4 * ADC_PRE * ADC_OSR) == 0 &&
               ADC_MCLK_HZ / (4 * ADC_PRE * ADC_OSR) == ADC_SAMPLE_RATE, "ADC clock settings mismatch");
_Static_assert(ADC_SAMPLE_RATE % 300 == 0, "Sample rate must be a multiple of 50Hz and 60Hz");

#define LINE_FREQ_DEFAULT   60             // 起動時の電源周波数 [Hz]
#define ADC_NPLC            10             // 積分時間 [PLC] (60Hz: 2500サンプル = 166.7ms, 50Hz: 3000サンプル = 200ms)
#define ADC_TRIGGER_TIMEOUT_MS 500         // トリガ測定 (read?) の待ち時間上限 [ms]

// LCD表示
#define LCD_SPLASH_MS       1500           // 起動メッセージの表示時間 [ms]
#define LCD_UPDATE_MS       100            // LCD更新周期 [ms] (積分結果の更新周期より短くする)
#define DISP_RESOLUTION     1e-4           // 電圧表示の分解能 [V] (100uV, "+12.0000 V")
#define DISP_DECIMALS       4              // 電圧表示の小数点以下の桁数
#define DISP_PA_INT_DIGITS  6              // Pa表示の整数部の桁数 (12V = 159984 Pa)

// 圧力換算 (入力電圧に比例, 10V = 133.32kPa)
#define PA_PER_VOLT         (133320.0 / 10.0) // [Pa/V]

// 調整 (ゲイン・オフセット)
// 補正後の電圧 = cal_gain * 未補正の電圧 + cal_offset
#define CAL_DEFAULT_GAIN    1.0            // ゲインの初期値
#define CAL_DEFAULT_OFFSET  0.0            // オフセットの初期値 [V]
#define CAL_REF_PLUS        12.0           // +側の基準電圧 [V]
#define CAL_REF_MINUS       (-12.0)        // -側の基準電圧 [V]
#define CAL_REF_TOLERANCE   0.1            // 基準電圧・測定値の許容ずれ (±10%)
#define CAL_GAIN_LIMIT      0.05           // 求めたゲインの許容範囲 (1 ± 5%)
#define CAL_AVERAGE         10             // 調整時に平均するNPLC結果の数
#define CAL_RESULT_TIMEOUT_MS 500          // NPLC結果1回あたりの待ち時間上限 [ms]

// 調整値のフラッシュ保存 (最終セクター。プログラム書き換えでは消えない)
#define CAL_FLASH_OFFSET    (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define CAL_FLASH_MAGIC     0x4C414356u    // "VCAL"
#define CAL_FLASH_TIMEOUT_MS 1000          // flash_safe_execute のタイムアウト [ms]

#define BUFFER_SIZE         64             // コマンドバッファサイズ

#ifndef FW_VERSION
#define FW_VERSION          "unknown"      // ファームウェアのバージョン (CMakeLists.txt で定義)
#endif
#define BOOTSEL_DELAY_MS    200            // BOOTSEL再起動前に応答とLCD表示を出し切る待ち時間 [ms] (LCD全面の書き換えは約65ms)

//=============================================================================
// グローバル変数
//=============================================================================
static char cmd_buffer[BUFFER_SIZE];       // コマンドバッファ
static uint32_t buffer_idx = 0;            // バッファインデックス

// NPLC積分 (割り込み内で更新)
static uint32_t line_freq = LINE_FREQ_DEFAULT;               // 電源周波数 [Hz]
static volatile uint32_t plc_samples = ADC_SAMPLE_RATE * ADC_NPLC / LINE_FREQ_DEFAULT; // NPLCのサンプル数
static int64_t  integ_sum = 0;             // 積分中の合計
static uint32_t integ_count = 0;           // 積分中のサンプル数
static bool     integ_over = false;        // 積分中に飽和したサンプルあり

// NPLC積分結果 (読み出しは adc_get_plc_raw でクリティカルセクション内で行う)
static int64_t  plc_sum = 0;               // NPLC分の合計
static uint32_t plc_count = 0;             // 合計したサンプル数
static bool     plc_over = false;          // 飽和したサンプルを含む
static bool     plc_valid = false;         // 結果あり
static uint32_t plc_seq = 0;               // NPLC結果の更新回数 (新しい結果の待ち合わせ用)

// 調整値
static double cal_gain = CAL_DEFAULT_GAIN;     // ゲイン補正 (傾き)
static double cal_offset = CAL_DEFAULT_OFFSET; // オフセット補正 (切片) [V]

// 調整の測定点 (calp / caln で測定し、setcal で調整値を計算)
typedef struct {
    double ref;                     // 基準電圧 (理論値) [V]
    double raw;                     // 未補正の測定値 [V]
    bool   valid;                   // 測定済み
} CalPoint;

static CalPoint cal_point_plus;     // +12V の測定点
static CalPoint cal_point_minus;    // -12V の測定点

// 表示単位 (read? の出力と LCD)
static bool unit_pa = true;         // true: Pa (起動時), false: V

// フラッシュに保存する調整データ
typedef struct {
    uint32_t magic;                 // CAL_FLASH_MAGIC
    double   gain;                  // ゲイン補正
    double   offset;                // オフセット補正 [V]
    uint32_t checksum;              // magic〜offset のチェックサム
} CalFlashData;

//=============================================================================
// 関数プロトタイプ宣言
//=============================================================================
static bool timer_callback(repeating_timer_t *rt);
static void init_rp2040(void);
static void process_command(const char *cmd);
static void handle_usb_input(void);
static void mcp3564_init(void);
static void mcp3564_fast_command(uint8_t fast_cmd);
static void mcp3564_write_reg(uint8_t reg, uint32_t data, uint8_t len);
static uint32_t mcp3564_read_reg_status(uint8_t reg, uint8_t len, uint8_t *status);
static void mclk_pwm_init(void);
static void adc_irq_callback(uint gpio, uint32_t events);
static void adc_integrator_reset(void);
static bool adc_get_plc_raw(double *volt, bool *over, uint32_t *seq);
static bool adc_get_voltage(double *volt, bool *over);
static bool adc_trigger_voltage(double *volt, bool *over);
static bool adc_measure_raw(uint32_t count, double *avg);
static double adc_code_to_voltage(double code);
static void cal_capture_point(const char *arg, double ref_default, CalPoint *point);
static uint32_t cal_checksum(const CalFlashData *data);
static bool cal_load_from_flash(void);
static bool cal_save_to_flash(void);
static void cal_flash_write(void *param);
static int resolution_decimals(double resolution);
static void format_fixed(char *buf, size_t size, double value, int int_digits, int decimals);
static void lcd_show_splash(void);
static void lcd_show_voltage(void);

//=============================================================================
// コマンドツリー構造体
//=============================================================================
typedef struct {
    const char *command;            // コマンド名
    void (*function)(const char *arg); // コマンドハンドラ
    const char *description;        // 説明
} CommandNode;

static void cmd_help(const char *arg);
static void cmd_idn(const char *arg);
static void cmd_version(const char *arg);
static void cmd_bootsel(const char *arg);
static void cmd_read_voltage(const char *arg);
static void cmd_trigger_read(const char *arg);
static void cmd_set_unit(const char *arg);
static void cmd_get_unit(const char *arg);
static void cmd_set_line(const char *arg);
static void cmd_get_line(const char *arg);
static void cmd_cal_plus(const char *arg);
static void cmd_cal_minus(const char *arg);
static void cmd_set_calibration(const char *arg);
static void cmd_reset_calibration(const char *arg);
static void cmd_apply_calibration(const char *arg);
static void cmd_get_calibration(const char *arg);

static const CommandNode command_tree[] = {
    {"help?", cmd_help, "Show available commands"},
    {"*idn?", cmd_idn, "Return device identification"},
    {"ver?", cmd_version, "Return firmware version"},
    {"bootsel", cmd_bootsel, "Reboot into BOOTSEL mode for firmware update (USB drive RPI-RP2)"},
    {"volt?", cmd_read_voltage, "Read latest input voltage in V (DC, integrated over 10 PLC)"},
    {"read?", cmd_trigger_read, "Trigger a new 10 PLC measurement and read it (V or Pa, see 'unit')"},
    {"unit", cmd_set_unit, "Set display unit Pa (default) or V, 10V = 133.32kPa (e.g., 'unit v')"},
    {"unit?", cmd_get_unit, "Show display unit"},
    {"line", cmd_set_line, "Set power line frequency 50 or 60 Hz (e.g., 'line 60')"},
    {"line?", cmd_get_line, "Show power line frequency and integration time"},
    {"calp", cmd_cal_plus, "Measure +12V reference (e.g., 'calp' or 'calp 12.00002')"},
    {"caln", cmd_cal_minus, "Measure -12V reference (e.g., 'caln' or 'caln -11.99997')"},
    {"setcal", cmd_set_calibration, "Calculate gain/offset from calp/caln and save to flash"},
    {"resetcal", cmd_reset_calibration, "Reset calibration to default values (not saved)"},
    {"applycal", cmd_apply_calibration, "Reload calibration from flash"},
    {"cal?", cmd_get_calibration, "Show calibration values"},
    {NULL, NULL, NULL}
};

//=============================================================================
// メイン関数
//=============================================================================
int main(void) {
    init_rp2040();              // RP2040を初期化
    lcd_show_splash();          // 起動メッセージを表示

    absolute_time_t next_lcd_update = make_timeout_time_ms(LCD_SPLASH_MS);
    while (true) {
        handle_usb_input();     // USB入力を処理 (ADCは割り込みで取得)
        if (time_reached(next_lcd_update)) {
            next_lcd_update = make_timeout_time_ms(LCD_UPDATE_MS);
            lcd_show_voltage(); // 測定値をLCDに表示
        }
    }
    return 0;
}

//=============================================================================
// RP2040初期化
//=============================================================================
static void init_rp2040(void) {
    // ADCのサンプリング周波数を割り切れる値にするため、システムクロックを変更 (周辺機器の初期化より前に行う)
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);

    stdio_init_all();           // USBシリアルを初期化

    // LCDピンを初期化
    const uint8_t lcd_pins[] = {LCD_PIN_D4, LCD_PIN_D5, LCD_PIN_D6, LCD_PIN_D7, LCD_PIN_E, LCD_PIN_RS};
    for (size_t i = 0; i < sizeof(lcd_pins) / sizeof(lcd_pins[0]); i++) {
        gpio_init(lcd_pins[i]);
        gpio_set_dir(lcd_pins[i], GPIO_OUT);
        gpio_put(lcd_pins[i], 0);
    }

    // BUSYピンを初期化 (外部プルアップあり)
    gpio_init(PIN_BUSY);
    gpio_set_dir(PIN_BUSY, GPIO_IN);
    gpio_disable_pulls(PIN_BUSY);

    // 1ms周期のタイマーを設定
    static repeating_timer_t timer;
    add_repeating_timer_ms(-1, timer_callback, NULL, &timer);

    // 周辺機器を初期化
    lcd_init();                 // LCDを初期化
    mcp3564_init();             // MCP3564R ADCを初期化

    // フラッシュから調整値を読み込み (未保存なら初期値)
    cal_load_from_flash();
}

//=============================================================================
// タイマーコールバック (1ms間隔)
//=============================================================================
static bool timer_callback(repeating_timer_t *rt) {
    lcd_process();              // LCD表示を処理
    return true;                // タイマーを継続
}

//=============================================================================
// USB入力処理
//=============================================================================
static void handle_usb_input(void) {
    int c = getchar_timeout_us(0); // 非ブロッキングで文字を取得
    if (c != PICO_ERROR_TIMEOUT) {
        if (buffer_idx < BUFFER_SIZE - 1) {
            cmd_buffer[buffer_idx++] = (char)c;
        }
        // CRLF (\r\n) を検出
        if (buffer_idx >= 2 && cmd_buffer[buffer_idx - 2] == '\r' && cmd_buffer[buffer_idx - 1] == '\n') {
            cmd_buffer[buffer_idx - 2] = '\0';
            process_command(cmd_buffer); // コマンドを処理
            buffer_idx = 0;
            memset(cmd_buffer, 0, BUFFER_SIZE);
        }
    }
}

//=============================================================================
// コマンド処理
//=============================================================================
static void process_command(const char *cmd) {
    char command[16];
    char arg[64] = "";          // 引数なしの場合は空文字列

    if (sscanf(cmd, "%15s %63[^\r\n]", command, arg) >= 1) {
        for (int i = 0; command_tree[i].command != NULL; i++) {
            if (strcasecmp(command, command_tree[i].command) == 0) {
                command_tree[i].function(arg);
                return;
            }
        }
        printf("Unknown command: %s\r\n", command);
    }
}

//=============================================================================
// コマンドハンドラ
//=============================================================================
static void cmd_help(const char *arg) {
    printf("Available commands:\r\n");
    for (int i = 0; command_tree[i].command != NULL; i++) {
        printf("  %s - %s\r\n", command_tree[i].command, command_tree[i].description);
    }
}

static void cmd_idn(const char *arg) {
    printf("VacuumGauge\r\n");
}

static void cmd_version(const char *arg) {
    printf("%s\r\n", FW_VERSION);
}

// ファームウェア更新: BOOTSELモードで再起動し、USBドライブ (RPI-RP2) として見えるようにする
// uf2ファイルをドライブにコピーすると書き込み後に自動で再起動する
static void cmd_bootsel(const char *arg) {
    printf("Rebooting to BOOTSEL\r\n");
    lcd_position(0, 0);
    lcd_printf("Firmware update ");
    lcd_position(0, 1);
    lcd_printf("  Waiting...    ");
    sleep_ms(BOOTSEL_DELAY_MS);  // USBへの応答とLCD表示 (タイマー割り込みで1文字ずつ) を出し切る
    reset_usb_boot(0, 0);        // MSD・PICOBOOT両方のインターフェースを有効にして再起動
}

static void cmd_read_voltage(const char *arg) {
    double volt;
    bool over;
    if (!adc_get_voltage(&volt, &over)) {
        printf("No ADC data\r\n");
        return;
    }
    printf("%.6f%s\r\n", volt, over ? " OVER" : "");
}

// トリガ測定: コマンド受信後に変換を開始し、新しく測定した結果を返す (単位は unit で選択)
static void cmd_trigger_read(const char *arg) {
    double volt;
    bool over;
    if (!adc_trigger_voltage(&volt, &over)) {
        printf("No ADC data\r\n");
        return;
    }
    // ADC 1LSB (入力換算) 以下の桁まで出力して24bitの分解能を落とさない
    // (1.57uV → 小数点以下6桁, Paでは 0.021Pa → 小数点以下2桁)
    double lsb = adc_code_to_voltage(1.0) * INPUT_SCALE;
    double value = volt;
    if (unit_pa) {
        lsb *= PA_PER_VOLT;
        value *= PA_PER_VOLT;
    }
    printf("%.*f%s\r\n", resolution_decimals(lsb), value, over ? " OVER" : "");
}

static void cmd_set_unit(const char *arg) {
    if (strcasecmp(arg, "v") == 0) {
        unit_pa = false;
    } else if (strcasecmp(arg, "pa") == 0) {
        unit_pa = true;
    } else {
        printf("Invalid unit. Use: unit <v|pa>\r\n");
        return;
    }
    cmd_get_unit(arg);
}

static void cmd_get_unit(const char *arg) {
    printf("Unit: %s\r\n", unit_pa ? "Pa" : "V");
}

static void cmd_set_line(const char *arg) {
    unsigned int freq;
    if (sscanf(arg, "%u", &freq) == 1 && (freq == 50 || freq == 60)) {
        line_freq = freq;
        plc_samples = ADC_SAMPLE_RATE * ADC_NPLC / freq;
        adc_integrator_reset(); // 積分途中の値を破棄
        cmd_get_line(arg);
    } else {
        printf("Invalid line frequency. Use: line <50|60>\r\n");
    }
}

static void cmd_get_line(const char *arg) {
    printf("Line: %lu Hz, %u PLC = %lu samples (%lu ms)\r\n",
           (unsigned long)line_freq, ADC_NPLC, (unsigned long)plc_samples,
           (unsigned long)(plc_samples * 1000 / ADC_SAMPLE_RATE));
}

// 調整手順: +12V を入力して calp → -12V を入力して caln → setcal で計算・保存
// 基準電圧の実測値が分かっている場合は引数で指定する (例: 'calp 12.00002')
static void cmd_cal_plus(const char *arg) {
    cal_capture_point(arg, CAL_REF_PLUS, &cal_point_plus);
}

static void cmd_cal_minus(const char *arg) {
    cal_capture_point(arg, CAL_REF_MINUS, &cal_point_minus);
}

static void cmd_set_calibration(const char *arg) {
    if (!cal_point_plus.valid || !cal_point_minus.valid) {
        printf("Measure both references first: 'calp' (+12V) and 'caln' (-12V)\r\n");
        return;
    }

    // 2点から傾きと切片を計算
    // 未補正の測定値を x、基準電圧 (理論値) を y とする
    double x1 = cal_point_plus.raw;     // 測定値 (+側)
    double x2 = cal_point_minus.raw;    // 測定値 (-側)
    double y1 = cal_point_plus.ref;     // 理論値 (+側)
    double y2 = cal_point_minus.ref;    // 理論値 (-側)

    double gain = (y2 - y1) / (x2 - x1);    // 傾き m = (y2 - y1) / (x2 - x1)
    double offset = y1 - gain * x1;         // 切片 b = y1 - m * x1

    if (!(fabs(gain - 1.0) <= CAL_GAIN_LIMIT)) {
        printf("Calculated gain %.9f is out of range. Calibration not changed\r\n", gain);
        return;
    }

    cal_gain = gain;
    cal_offset = offset;
    cal_point_plus.valid = false;
    cal_point_minus.valid = false;

    if (cal_save_to_flash()) {
        printf("Calibration saved:\r\n");
    } else {
        printf("Flash write failed. Calibration applied but not saved:\r\n");
    }
    cmd_get_calibration(arg);
}

static void cmd_reset_calibration(const char *arg) {
    cal_gain = CAL_DEFAULT_GAIN;
    cal_offset = CAL_DEFAULT_OFFSET;
    printf("Calibration reset to default values (use 'applycal' to restore saved values)\r\n");
}

static void cmd_apply_calibration(const char *arg) {
    if (cal_load_from_flash()) {
        printf("Calibrated values applied\r\n");
    } else {
        printf("No calibration data in flash, using defaults\r\n");
    }
    cmd_get_calibration(arg);
}

static void cmd_get_calibration(const char *arg) {
    printf("  Gain: %.9f, Offset: %+.9f V\r\n", cal_gain, cal_offset);
    if (cal_point_plus.valid) {
        printf("  +ref %+.6f V: measured %+.7f V (uncalibrated)\r\n", cal_point_plus.ref, cal_point_plus.raw);
    }
    if (cal_point_minus.valid) {
        printf("  -ref %+.6f V: measured %+.7f V (uncalibrated)\r\n", cal_point_minus.ref, cal_point_minus.raw);
    }
}

//=============================================================================
// MCP3564R ADC制御
//=============================================================================
static void mcp3564_init(void) {
    spi_init(SPI_PORT, SPI_BAUDRATE); // SPI初期化
    spi_set_format(SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST); // SPIモード0,0
    gpio_set_function(PIN_SPI_RX, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SPI_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SPI_TX, GPIO_FUNC_SPI);
    gpio_init(PIN_SPI_CS);
    gpio_set_dir(PIN_SPI_CS, GPIO_OUT);
    gpio_put(PIN_SPI_CS, 1);

    gpio_init(PIN_IRQ_MDAT);    // データレディ割り込み (アクティブLow)
    gpio_set_dir(PIN_IRQ_MDAT, GPIO_IN);
    gpio_pull_up(PIN_IRQ_MDAT);

    mclk_pwm_init();            // MCLK供給開始

    sleep_ms(10);
    mcp3564_fast_command(MCP3564_FAST_RESET); // デバイスリセット
    sleep_ms(1);

    // 変換モード以外の設定を先に書き込み、最後にCONFIG0で変換を開始する
    mcp3564_write_reg(MCP3564_REG_CONFIG1,
                      (ADC_PRE_CODE << MCP3564_CONFIG1_PRE_SHIFT) | (ADC_OSR_CODE << MCP3564_CONFIG1_OSR_SHIFT), 1);
    mcp3564_write_reg(MCP3564_REG_CONFIG2, MCP3564_CONFIG2_VAL, 1);
    mcp3564_write_reg(MCP3564_REG_CONFIG3, MCP3564_CONFIG3_VAL, 1);
    mcp3564_write_reg(MCP3564_REG_IRQ, MCP3564_IRQ_VAL, 1);
    mcp3564_write_reg(MCP3564_REG_MUX, MCP3564_MUX_VAL, 1);
    mcp3564_write_reg(MCP3564_REG_CONFIG0, MCP3564_CONFIG0_VAL, 1);

    // /IRQ の立ち下がりで変換結果を読む
    // LCD処理(タイマー割り込み)は1文字に数百usかかるため、それより高い優先度にしてサンプル欠落を防ぐ
    gpio_set_irq_enabled_with_callback(PIN_IRQ_MDAT, GPIO_IRQ_EDGE_FALL, true, adc_irq_callback);
    irq_set_priority(IO_IRQ_BANK0, PICO_HIGHEST_IRQ_PRIORITY);

    mcp3564_fast_command(MCP3564_FAST_CONV_START); // 変換開始
}

// SPIアクセスはメイン処理と割り込みの両方から行うため、CS Low〜High の間は割り込みを禁止する
static void mcp3564_fast_command(uint8_t fast_cmd) {
    uint8_t tx_buf = MCP3564_CMD(fast_cmd, MCP3564_CMD_FAST);
    uint32_t irq_state = save_and_disable_interrupts();
    gpio_put(PIN_SPI_CS, 0);
    spi_write_blocking(SPI_PORT, &tx_buf, 1);
    gpio_put(PIN_SPI_CS, 1);
    restore_interrupts(irq_state);
}

// レジスタ書き込み (len: レジスタのバイト数 1〜3)
static void mcp3564_write_reg(uint8_t reg, uint32_t data, uint8_t len) {
    uint8_t tx_buf[4];
    tx_buf[0] = MCP3564_CMD(reg, MCP3564_CMD_IWRITE);
    for (uint8_t i = 0; i < len; i++) {
        tx_buf[1 + i] = (data >> (8 * (len - 1 - i))) & 0xFF; // MSBファースト
    }
    uint32_t irq_state = save_and_disable_interrupts();
    gpio_put(PIN_SPI_CS, 0);
    spi_write_blocking(SPI_PORT, tx_buf, 1 + len);
    gpio_put(PIN_SPI_CS, 1);
    restore_interrupts(irq_state);
}

// レジスタ読み出し (len: レジスタのバイト数 1〜4, status: ステータスバイトの格納先)
static uint32_t mcp3564_read_reg_status(uint8_t reg, uint8_t len, uint8_t *status) {
    uint8_t tx_buf[5] = {0};
    uint8_t rx_buf[5] = {0};
    uint32_t data = 0;

    tx_buf[0] = MCP3564_CMD(reg, MCP3564_CMD_SREAD);
    uint32_t irq_state = save_and_disable_interrupts();
    gpio_put(PIN_SPI_CS, 0);
    spi_write_read_blocking(SPI_PORT, tx_buf, rx_buf, 1 + len); // rx_buf[0]はステータスバイト
    gpio_put(PIN_SPI_CS, 1);
    restore_interrupts(irq_state);

    *status = rx_buf[0];
    for (uint8_t i = 0; i < len; i++) {
        data = (data << 8) | rx_buf[1 + i];
    }
    return data;
}

//=============================================================================
// MCLK (PWM) 制御
//=============================================================================
// システムクロックを ADC_MCLK_PERIOD 分周したクロックを出力 (分周なし, 小数分周なしでジッタを避ける)
static void mclk_pwm_init(void) {
    gpio_set_function(PIN_MCLK, GPIO_FUNC_PWM); // MCLKピンをPWMに設定
    uint slice_num = pwm_gpio_to_slice_num(PIN_MCLK);
    pwm_set_clkdiv_int_frac(slice_num, 1, 0);
    pwm_set_wrap(slice_num, ADC_MCLK_PERIOD - 1);
    pwm_set_gpio_level(PIN_MCLK, ADC_MCLK_PERIOD / 2); // 周期15ならデューティ 7/15 = 46.7%
    pwm_set_enabled(slice_num, true);
}

//=============================================================================
// ADC処理
//=============================================================================
// 変換完了 (/IRQ 立ち下がり) 割り込み: 変換結果を読んでNPLC分積分する
static void adc_irq_callback(uint gpio, uint32_t events) {
    if (gpio != PIN_IRQ_MDAT) {
        return;
    }

    uint8_t status;
    // 32bitフォーマット: 上位8bitが符号拡張されているのでそのままint32_tで扱える
    int32_t code = (int32_t)mcp3564_read_reg_status(MCP3564_REG_ADCDATA, 4, &status);
    if (status & MCP3564_STATUS_DR) {
        return;                 // 新しいデータではない (POR等の割り込み)
    }

    integ_sum += code;
    integ_over |= (code >= ADC_CODE_MAX || code <= ADC_CODE_MIN);
    integ_count++;

    if (integ_count >= plc_samples) {
        plc_sum = integ_sum;
        plc_count = integ_count;
        plc_over = integ_over;
        plc_valid = true;
        plc_seq++;
        integ_sum = 0;
        integ_count = 0;
        integ_over = false;
    }
}

// 積分を最初からやり直す (電源周波数の変更、トリガ測定、フラッシュ書き込み後)
static void adc_integrator_reset(void) {
    uint32_t irq_state = save_and_disable_interrupts();
    gpio_acknowledge_irq(PIN_IRQ_MDAT, GPIO_IRQ_EDGE_FALL); // 変更前の変換完了を破棄
    integ_sum = 0;
    integ_count = 0;
    integ_over = false;
    plc_valid = false;
    restore_interrupts(irq_state);
}

// 最新のNPLC積分結果を未補正の入力電圧で取得 (結果がなければfalse)
// seq には結果の更新回数を返す (新しい結果が出たかどうかの判定用)
static bool adc_get_plc_raw(double *volt, bool *over, uint32_t *seq) {
    uint32_t irq_state = save_and_disable_interrupts();
    bool valid = plc_valid;
    int64_t sum = plc_sum;
    uint32_t count = plc_count;
    *over = plc_over;
    *seq = plc_seq;
    restore_interrupts(irq_state);

    if (!valid) {
        return false;
    }
    // NPLCの平均コードをADC入力電圧に換算し、入力アンプの倍率で J1 の入力電圧に戻す
    *volt = adc_code_to_voltage((double)sum / count) * INPUT_SCALE;
    return true;
}

// 最新のNPLC積分結果を調整済みの入力電圧で取得 (結果がなければfalse)
static bool adc_get_voltage(double *volt, bool *over) {
    uint32_t seq;
    double raw;
    if (!adc_get_plc_raw(&raw, over, &seq)) {
        return false;
    }
    *volt = cal_gain * raw + cal_offset;
    return true;
}

// ADCの変換を再開 (デジタルフィルタをリセット) して積分を最初からやり直し、
// その後に完了した結果を調整済みの入力電圧で取得 (タイムアウトならfalse)
static bool adc_trigger_voltage(double *volt, bool *over) {
    // 変換開始と積分リセットの間に変換完了割り込みが入らないよう、まとめて割り込み禁止で行う
    uint32_t irq_state = save_and_disable_interrupts();
    mcp3564_fast_command(MCP3564_FAST_CONV_START);
    adc_integrator_reset();     // 以前の結果は無効になるため、次に取得できるのは新しい結果
    restore_interrupts(irq_state);

    absolute_time_t timeout = make_timeout_time_ms(ADC_TRIGGER_TIMEOUT_MS);
    while (!time_reached(timeout)) {
        if (adc_get_voltage(volt, over)) {
            return true;
        }
        sleep_ms(1);
    }
    return false;
}

// 新しいNPLC結果を count 回平均した未補正の入力電圧を取得 (タイムアウトや飽和ならfalse)
// コマンド実行前から積分中だった結果は入力切り替えの途中を含む可能性があるため、最初の1回は捨てる
static bool adc_measure_raw(uint32_t count, double *avg) {
    double volt;
    double sum = 0.0;
    bool over;
    uint32_t seq;
    uint32_t last_seq;
    uint32_t n = 0;
    bool discarded = false;

    adc_get_plc_raw(&volt, &over, &last_seq);
    absolute_time_t timeout = make_timeout_time_ms((count + 2) * CAL_RESULT_TIMEOUT_MS);
    while (n < count) {
        if (time_reached(timeout)) {
            return false;
        }
        if (adc_get_plc_raw(&volt, &over, &seq) && seq != last_seq) {
            last_seq = seq;
            if (!discarded) {
                discarded = true;
                continue;
            }
            if (over) {
                return false;
            }
            sum += volt;
            n++;
        }
        sleep_ms(1);
    }
    *avg = sum / count;
    return true;
}

// ADC変換値をADC入力電圧に換算
static double adc_code_to_voltage(double code) {
    return code * ADC_VREF / ADC_FULL_SCALE / ADC_PGA_GAIN;
}

//=============================================================================
// 調整
//=============================================================================
// 基準電圧を入力した状態で測定し、調整の測定点として記録する
static void cal_capture_point(const char *arg, double ref_default, CalPoint *point) {
    double ref = ref_default;
    double raw;

    // 引数があれば基準電圧の実測値として使う
    if (arg[0] != '\0' && sscanf(arg, "%lf", &ref) != 1) {
        printf("Invalid reference voltage\r\n");
        return;
    }
    if (fabs(ref - ref_default) > fabs(ref_default) * CAL_REF_TOLERANCE) {
        printf("Reference voltage must be near %+.1f V\r\n", ref_default);
        return;
    }

    printf("Measuring %+.6f V reference (%u x %u PLC)...\r\n", ref, CAL_AVERAGE, ADC_NPLC);
    lcd_position(0, 0);
    lcd_printf("CAL %+8.4f V  ", ref);

    if (!adc_measure_raw(CAL_AVERAGE, &raw)) {
        printf("Measurement failed (no ADC data or over range)\r\n");
        return;
    }
    // 測定値が基準電圧から大きく外れていれば、入力間違い (極性・未接続) とみなす
    if (fabs(raw - ref) > fabs(ref) * CAL_REF_TOLERANCE) {
        printf("Measured %+.6f V is too far from reference %+.6f V. Check the input\r\n", raw, ref);
        return;
    }

    point->ref = ref;
    point->raw = raw;
    point->valid = true;
    printf("Reference %+.6f V: measured %+.7f V (uncalibrated)\r\n", ref, raw);
}

// 調整データのチェックサム (FNV-1a, magic〜offset)
static uint32_t cal_checksum(const CalFlashData *data) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < offsetof(CalFlashData, checksum); i++) {
        hash = (hash ^ p[i]) * 16777619u;
    }
    return hash;
}

// フラッシュから調整値を読み込む (データがない・壊れている場合は初期値にしてfalse)
static bool cal_load_from_flash(void) {
    const CalFlashData *data = (const CalFlashData *)(XIP_BASE + CAL_FLASH_OFFSET);

    if (data->magic != CAL_FLASH_MAGIC || data->checksum != cal_checksum(data) ||
        !(fabs(data->gain - 1.0) <= CAL_GAIN_LIMIT)) {
        cal_gain = CAL_DEFAULT_GAIN;
        cal_offset = CAL_DEFAULT_OFFSET;
        return false;
    }
    cal_gain = data->gain;
    cal_offset = data->offset;
    return true;
}

// フラッシュの消去・書き込み (flash_safe_execute から割り込み禁止状態で呼ばれる)
static void cal_flash_write(void *param) {
    flash_range_erase(CAL_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CAL_FLASH_OFFSET, (const uint8_t *)param, FLASH_PAGE_SIZE);
}

// フラッシュに調整値を保存
static bool cal_save_to_flash(void) {
    CalFlashData data;
    uint8_t page[FLASH_PAGE_SIZE];

    memset(&data, 0, sizeof(data)); // パディングも含めて初期化 (チェックサムを一定にする)
    data.magic = CAL_FLASH_MAGIC;
    data.gain = cal_gain;
    data.offset = cal_offset;
    data.checksum = cal_checksum(&data);

    memset(page, 0xFF, sizeof(page));
    memcpy(page, &data, sizeof(data));
    int rc = flash_safe_execute(cal_flash_write, page, CAL_FLASH_TIMEOUT_MS);

    // 書き込み中は割り込みが止まりADCサンプルが欠落するため、積分をやり直す
    adc_integrator_reset();

    // 書き込み後に整合性チェック
    return rc == PICO_OK && memcmp((const void *)(XIP_BASE + CAL_FLASH_OFFSET), &data, sizeof(data)) == 0;
}

//=============================================================================
// 表示用の数値整形
//=============================================================================
// 分解能を表せる小数点以下の桁数 (例 1e-4 → 4, 1.57e-6 → 6, 1.33 → 0)
static int resolution_decimals(double resolution) {
    int decimals = (int)ceil(-log10(resolution) - 1e-9); // 1e-4 等が誤差で1桁増えないようにする
    return (decimals < 0) ? 0 : decimals;
}

// 符号を先頭の固定位置に置き、整数部の上位桁のゼロをスペースにした固定小数点の文字列
// 例 (int_digits=2, decimals=4): 12.0 → "+12.0000", -1.2345 → "- 1.2345", -0.00001 → "+ 0.0000"
static void format_fixed(char *buf, size_t size, double value, int int_digits, int decimals) {
    uint32_t divisor = 1;
    for (int i = 0; i < decimals; i++) {
        divisor *= 10;
    }
    // 表示単位のカウントに丸めてから整数演算で整形する (丸めて0になった負の値は+にする)
    int32_t count = (int32_t)llround(value * divisor);
    uint32_t abs_count = (uint32_t)abs(count);
    char sign = (count < 0) ? '-' : '+';
    if (decimals > 0) {
        snprintf(buf, size, "%c%*lu.%0*lu", sign, int_digits, (unsigned long)(abs_count / divisor),
                 decimals, (unsigned long)(abs_count % divisor));
    } else {
        snprintf(buf, size, "%c%*lu", sign, int_digits, (unsigned long)abs_count);
    }
}

//=============================================================================
// LCD表示
//=============================================================================
// 起動メッセージ
static void lcd_show_splash(void) {
    lcd_position(0, 0);
    lcd_printf("  Vacuum Gauge  ");
    lcd_position(0, 1);
    lcd_printf("    Monitor     ");
}

// 1行目: NPLC積分した入力電圧 (±12V 固定, 100uV分解能)  例 "   +12.0000 V   ", "   + 1.2345 V   "
//        Pa表示では電圧表示の分解能 100uV = 1.33Pa を表せる桁 (1Pa) まで  例 "   +133320 Pa   "
// 2行目: 先頭5文字 + 積分時間                             例 "      10PLC 60Hz", "WARM  10PLC 60Hz"
//        先頭5文字は BUSY が High (ウォームアップ中) なら "WARM"、Low なら空白
static void lcd_show_voltage(void) {
    double volt;
    bool over;
    char num[12];

    lcd_position(0, 0);
    if (!adc_get_voltage(&volt, &over)) {
        lcd_printf("   ---------    ");
    } else if (over) {
        lcd_printf("  OVER RANGE    ");  // 積分中にADC入力が飽和 (入力 約±13.2V超)
    } else if (unit_pa) {
        format_fixed(num, sizeof(num), volt * PA_PER_VOLT, DISP_PA_INT_DIGITS,
                     resolution_decimals(DISP_RESOLUTION * PA_PER_VOLT));
        lcd_printf("   %s Pa   ", num);
    } else {
        format_fixed(num, sizeof(num), volt, 2, DISP_DECIMALS);
        lcd_printf("   %s V   ", num);
    }

    lcd_position(0, 1);
    lcd_printf("%-5s %2uPLC %2luHz", gpio_get(PIN_BUSY) ? "WARM" : "", ADC_NPLC, (unsigned long)line_freq);
}

//*****************************************************************************
// ファイル終わり
//*****************************************************************************
