#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/twai.h"
#include "led_strip.h" // WS2812B 제어를 위한 컴포넌트 추가
#include "nvs_flash.h" // NVS 파티션 초기화 및 플래시 입출력 헤더
#include "nvs.h"
#include "esp_heap_caps.h"

// Waveshare 제공 헤더
#include "waveshare_rgb_lcd_port.h"
#include "lvgl.h"
#include "ui.h"

const char *TAG = "TusDash";

// 시뮬레이션용 변수
int current_rpm = 800;
int current_speed = 0;
int current_gear = 1;
bool is_accelerating = true;

static uint64_t app_start_time_us = 0;
static uint64_t last_lap_time_us = 0;
static int lap_count = 0;
static uint64_t lap_times_us[3] = {0};

// 시간 상태 에뮬레이션용 변수 (내부 인디케이터 깜빡임 타이머용)
static int virtual_sec = 0;
static int virtual_tick_cnt = 0;

static bool is_lap_running = false;
static bool is_engine_started = false;
static uint32_t startup_time_ms = 0;

// 커스텀 UI 설정 전역 변수
static bool opt_led_enabled = true;      // LED 전체 켜기/끄기
static int opt_led_brightness = 80;       // LED 동작 밝기 (0~127 범위, 기본 80)
static int opt_start_rpm = 1000;          // LED 차오르기 시작 RPM (NVS 연동)
static int opt_max_led_rpm = 5000;         // LED 8구 모두 꽉 차는 RPM (NVS 연동)
static int opt_shift_rpm = 5500;          // LED 변속 타이밍 반짝임 RPM (NVS 연동)

// CAN 연동용 전역 변수 (GK.dbc 기반)
static volatile uint64_t last_can_rx_time_ms = 0;
static volatile int can_decoded_rpm = 0;
static volatile int can_decoded_speed = 0;
static volatile int can_decoded_tps = 0;
static volatile bool can_decoded_ac_comp = false;
static volatile bool can_decoded_eng_check = false;
static volatile bool can_decoded_engine_on = false; // 엔진 시동 상태 변수
static volatile float can_decoded_battery_v = 0.0f;
static volatile bool can_decoded_key_stat = false;
static volatile int can_decoded_coolant = 30;

// 수동 시뮬레이션 모드 전환용 변수
static int speed_touch_count = 0;
static uint64_t last_speed_touch_time_ms = 0;
static bool is_sim_mode_forced = false; // 기본은 실차 모드(CAN)

// 커스텀 UI 오브젝트 (아이콘 캔버스 및 버퍼 - 56x56 해상도 최적화 적용)
#define ICON_SIZE 56
static lv_color_t * ac_icon_buf = NULL;
static lv_color_t * engine_icon_buf = NULL;
static lv_color_t * check_icon_buf = NULL;
static lv_color_t * led_state_buf = NULL; // LED 상태 표시 버퍼
static lv_color_t * key_icon_buf = NULL; // 키 상태 표시 버퍼

static lv_obj_t * ac_icon_canvas = NULL;
static lv_obj_t * engine_icon_canvas = NULL;
static lv_obj_t * check_icon_canvas = NULL;
static lv_obj_t * led_state_canvas = NULL; // LED 상태 표시 캔버스
static lv_obj_t * key_icon_canvas = NULL; // 키 상태 표시 캔버스

static lv_obj_t * lbl_tps = NULL;   // TPS 라벨
static lv_obj_t * lbl_coolant = NULL; // 냉각수 온도 라벨

static lv_obj_t * led_modal_panel = NULL;     // LED 설정 모달 패널
static lv_obj_t * sw_led_enable = NULL;       // LED ON/OFF 스위치
static lv_obj_t * slider_led_brightness = NULL; // LED 밝기 슬라이더

static lv_obj_t * rpm_modal_panel = NULL;     // RPM 설정 모달 패널
static lv_obj_t * slider_start_rpm = NULL;    // LED 시작 RPM 설정 슬라이더
static lv_obj_t * slider_max_led_rpm = NULL;   // LED 꽉 참 RPM 설정 슬라이더
static lv_obj_t * slider_shift_rpm = NULL;    // LED 변속 RPM 설정 슬라이더
static lv_obj_t * lbl_val_start_rpm = NULL;   // 시작 RPM 피드백 라벨
static lv_obj_t * lbl_val_max_led_rpm = NULL;  // 꽉 참 RPM 피드백 라벨
static lv_obj_t * lbl_val_shift_rpm = NULL;   // 변속 RPM 피드백 라벨

// WS2812B LED 스트립 핸들 및 속성 선언 (GPIO 6번 사용)
#define LED_STRIP_GPIO 6
#define LED_STRIP_NUM_LEDS 8
static led_strip_handle_t led_strip_dev = NULL;

// NVS 비휘발성 저장 시스템: 설정값 영구 보존용 파일 I/O
void load_led_settings(void) {
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("storage", NVS_READONLY, &my_handle);
    if (err == ESP_OK) {
        uint8_t led_on = 1;
        int32_t led_bright = 80;
        int32_t start_rpm = 1000;
        int32_t max_led_rpm = 5000;
        int32_t shift_rpm = 5500;
        
        nvs_get_u8(my_handle, "led_on", &led_on);
        nvs_get_i32(my_handle, "led_bright", &led_bright);
        nvs_get_i32(my_handle, "start_rpm", &start_rpm);
        nvs_get_i32(my_handle, "max_led_rpm", &max_led_rpm);
        nvs_get_i32(my_handle, "shift_rpm", &shift_rpm);
        
        opt_led_enabled = (led_on != 0);
        opt_led_brightness = (int)led_bright;
        opt_start_rpm = (int)start_rpm;
        opt_max_led_rpm = (int)max_led_rpm;
        opt_shift_rpm = (int)shift_rpm;
        
        nvs_close(my_handle);
        ESP_LOGI(TAG, "Loaded settings from NVS: LED ON=%d, Brightness=%d, Start=%d, Full=%d, Shift=%d", 
                 opt_led_enabled, opt_led_brightness, opt_start_rpm, opt_max_led_rpm, opt_shift_rpm);
    } else {
        ESP_LOGI(TAG, "No saved settings found in NVS (using defaults)");
    }
}

void save_led_settings(void) {
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);
    if (err == ESP_OK) {
        uint8_t led_on = opt_led_enabled ? 1 : 0;
        int32_t led_bright = (int32_t)opt_led_brightness;
        int32_t start_rpm = (int32_t)opt_start_rpm;
        int32_t max_led_rpm = (int32_t)opt_max_led_rpm;
        int32_t shift_rpm = (int32_t)opt_shift_rpm;
        
        nvs_set_u8(my_handle, "led_on", led_on);
        nvs_set_i32(my_handle, "led_bright", led_bright);
        nvs_set_i32(my_handle, "start_rpm", start_rpm);
        nvs_set_i32(my_handle, "max_led_rpm", max_led_rpm);
        nvs_set_i32(my_handle, "shift_rpm", shift_rpm);
        
        nvs_commit(my_handle);
        nvs_close(my_handle);
        ESP_LOGI(TAG, "Saved settings to NVS: LED ON=%d, Brightness=%d, Start=%d, Full=%d, Shift=%d", 
                 opt_led_enabled, opt_led_brightness, opt_start_rpm, opt_max_led_rpm, opt_shift_rpm);
    } else {
        ESP_LOGE(TAG, "Failed to open NVS storage for saving: %s", esp_err_to_name(err));
    }
}

// 백그라운드 CAN(TWAI) 수신 태스크
static void can_rx_task(void *pvParameters) {
    twai_message_t message;
    ESP_LOGI(TAG, "CAN Rx Task Started");
    while (1) {
        // 100ms 타임아웃 대기하며 메시지 수신
        if (twai_receive(&message, pdMS_TO_TICKS(100)) == ESP_OK) {
            uint64_t now_ms = esp_timer_get_time() / 1000;
            
            // 수신 데이터 파싱
            if (message.identifier == 790) { // DME1
                // RPM: 16비트 Intel 포맷 (바이트 2~3), factor 0.25 (유저 요청 변경)
                uint16_t raw_rpm = (message.data[3] << 8) | message.data[2];
                can_decoded_rpm = (int)(raw_rpm * 0.25f);
                
                // Speed: 8비트 Motorola 포맷 (바이트 6), factor 1.0
                can_decoded_speed = message.data[6];
                
                // AC_Comp: 1비트 Motorola 포맷 (바이트 0, 비트 6)
                can_decoded_ac_comp = ((message.data[0] >> 6) & 0x01) != 0;
                
                // Key_Stat: 1비트 Motorola 포맷 (바이트 0, 비트 0)
                can_decoded_key_stat = (message.data[0] & 0x01) != 0;
                
                last_can_rx_time_ms = now_ms;
            } 
            else if (message.identifier == 809) { // DME2
                // Gas_Pedal_Position: 8비트 Motorola 포맷 (바이트 5), factor 0.390625
                can_decoded_tps = (int)(message.data[5] * 0.390625f);
                
                // Coolant_TEMP: 8비트 Motorola 포맷 (바이트 1), factor 0.75, offset -48
                can_decoded_coolant = (int)(message.data[1] * 0.75f - 48.0f);
                
                // ENG_Stop_stat: 8비트 Motorola 포맷 (바이트 4), factor 0.390625
                // 0 이면 시동 온 (Engine Running), 0 이 아니면 시동 꺼짐 (Engine Stopped)
                can_decoded_engine_on = (message.data[4] == 0);
                
                last_can_rx_time_ms = now_ms;
            } 
            else if (message.identifier == 1349) { // DME4
                // Battery_V: 8비트 Motorola 포맷 (바이트 3), factor 0.1
                can_decoded_battery_v = message.data[3] * 0.1f;
                
                // ENG_check_lamp: 1비트 Motorola 포맷 (바이트 0, 비트 1)
                can_decoded_eng_check = ((message.data[0] >> 1) & 0x01) != 0;
                
                last_can_rx_time_ms = now_ms;
            }
        }
    }
}

// 1. CAN 버스 (TWAI) 켜기
void setup_can_bus(void) {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_15, GPIO_NUM_16, TWAI_MODE_LISTEN_ONLY);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS(); 
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
        twai_start();
        ESP_LOGI(TAG, "CAN Bus Listen Only Started");
        
        // CAN Rx 태스크 생성 추가 (우선순위 5 정도로 설정, Core 1에서 구동)
        xTaskCreatePinnedToCore(can_rx_task, "can_rx_task", 4096, NULL, 5, NULL, 1);
    }
}

// 2. RPM, 속도 올렸다 내렸다 하는 타이머 (50ms 마다 실행)
static void format_time_ms(char *buf, uint64_t us)
{
    uint64_t total_ms = us / 1000;
    int minutes = (total_ms / 60000) % 60;
    int seconds = (total_ms / 1000) % 60;
    int millis = total_ms % 1000;
    snprintf(buf, 32, "%02d:%02d.%03d", minutes, seconds, millis);
}

// 속도(km/h)와 RPM 기반으로 기어 단수를 유추하는 함수 (기어 CAN 데이터 부재 시 활용)
static int estimate_gear(int speed, int rpm) {
    // 시동 직후(첫 3초간)이거나 시동이 켜지지 않은 상태면 N단
    if (!is_engine_started || (esp_log_timestamp() - startup_time_ms < 3000)) {
        return 0; // N
    }

    // 정차 중이거나 RPM이 비정상적으로 낮으면 N단
    if (speed < 3 || rpm < 500) {
        return 0; // N (중립 또는 정지)
    }

    // 1000 RPM 당 속도 비율
    float ratio = (float)speed * 1000.0f / (float)rpm;

    // 기어 단수를 추측하기 힘든 비정상 비율 조건 (예: 클러치를 밟은 주행 상태 등) -> N단 판정
    if (ratio < 5.0f || ratio > 45.0f) {
        return 0; // N
    }

    // 투카 5단 기준 1000 RPM 당 속도 경계값으로 판정
    if (ratio < 11.5f) {
        return 1;
    } else if (ratio < 17.8f) {
        return 2;
    } else if (ratio < 24.6f) {
        return 3;
    } else if (ratio < 31.6f) {
        return 4;
    } else {
        return 5;
    }
}

// 눈송이 (A/C COMP) 아이콘 드로잉 (56x56 최적화)
static void draw_snowflake(lv_obj_t * canvas, lv_color_t color) {
    lv_canvas_fill_bg(canvas, lv_color_hex(0x1A1A1A), LV_OPA_COVER); 
    
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = color;
    line_dsc.width = 3; // 선 굵기 조절 (56 해상도에 맞게)
    
    // 십자축 (28, 28 중심)
    lv_point_t pts1[2] = {{28, 7}, {28, 49}};
    lv_canvas_draw_line(canvas, pts1, 2, &line_dsc);
    lv_point_t pts2[2] = {{7, 28}, {49, 28}};
    lv_canvas_draw_line(canvas, pts2, 2, &line_dsc);
    
    // 대각선 X
    lv_point_t pts3[2] = {{14, 14}, {42, 42}};
    lv_canvas_draw_line(canvas, pts3, 2, &line_dsc);
    lv_point_t pts4[2] = {{14, 42}, {42, 14}};
    lv_canvas_draw_line(canvas, pts4, 2, &line_dsc);
    
    // 눈송이 가지 곁선 디테일
    line_dsc.width = 2;
    
    // 수직선 곁가지
    lv_point_t branch1_1[2] = {{22, 11}, {28, 17}};
    lv_canvas_draw_line(canvas, branch1_1, 2, &line_dsc);
    lv_point_t branch1_2[2] = {{34, 11}, {28, 17}};
    lv_canvas_draw_line(canvas, branch1_2, 2, &line_dsc);
    
    lv_point_t branch2_1[2] = {{22, 45}, {28, 39}};
    lv_canvas_draw_line(canvas, branch2_1, 2, &line_dsc);
    lv_point_t branch2_2[2] = {{34, 45}, {28, 39}};
    lv_canvas_draw_line(canvas, branch2_2, 2, &line_dsc);

    // 수평선 곁가지
    lv_point_t branch3_1[2] = {{11, 22}, {17, 28}};
    lv_canvas_draw_line(canvas, branch3_1, 2, &line_dsc);
    lv_point_t branch3_2[2] = {{11, 34}, {17, 28}};
    lv_canvas_draw_line(canvas, branch3_2, 2, &line_dsc);
    
    lv_point_t branch4_1[2] = {{45, 22}, {39, 28}};
    lv_canvas_draw_line(canvas, branch4_1, 2, &line_dsc);
    lv_point_t branch4_2[2] = {{45, 34}, {39, 28}};
    lv_canvas_draw_line(canvas, branch4_2, 2, &line_dsc);
}

// 엔진 경고등 (ENG CHECK) 아이콘 드로잉 (56x56 최적화)
static void draw_engine_check_icon(lv_obj_t * canvas, lv_color_t color) {
    lv_canvas_fill_bg(canvas, lv_color_hex(0x1A1A1A), LV_OPA_COVER);
    
    lv_draw_rect_dsc_t rect_dsc;
    lv_draw_rect_dsc_init(&rect_dsc);
    rect_dsc.bg_color = color;
    rect_dsc.bg_opa = LV_OPA_COVER;
    rect_dsc.border_width = 0;
    
    // 1. 엔진 중심 몸체 (가로형 메인 블록)
    lv_canvas_draw_rect(canvas, 16, 20, 23, 18, &rect_dsc);
    
    // 2. 엔진 상단 밸브 헤더 커버
    lv_canvas_draw_rect(canvas, 20, 14, 14, 6, &rect_dsc);
    
    // 3. 엔진 상단 오일/주유 캡 돌기
    lv_canvas_draw_rect(canvas, 24, 8, 6, 6, &rect_dsc);
    
    // 4. 우측 노즐/수도꼭지 코 (가로 연결 배관)
    lv_canvas_draw_rect(canvas, 39, 26, 6, 6, &rect_dsc);
    
    // 5. 우측 노즐/수도꼭지 수직 필터 캡
    lv_canvas_draw_rect(canvas, 44, 22, 5, 16, &rect_dsc);
    
    // 6. 좌측 크랭크/팬 벨트 풀리 마운트
    lv_canvas_draw_rect(canvas, 9, 23, 6, 14, &rect_dsc);
    
    // 7. 좌측 팬 벨트 돌기 캡 (계기판 엔진 모양 완성용 세로바)
    lv_canvas_draw_rect(canvas, 11, 17, 3, 25, &rect_dsc);

    // 8. 디테일 사선 벨트 연결 (벨트 라인)
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = color;
    line_dsc.width = 3;
    lv_point_t belt_line[2] = {{20, 14}, {11, 23}};
    lv_canvas_draw_line(canvas, belt_line, 2, &line_dsc);
}

// 엔진 가동 (ENGINE RUNNING) 아이콘 드로잉 (56x56 최적화)
static void draw_engine_on_icon(lv_obj_t * canvas, lv_color_t color) {
    lv_canvas_fill_bg(canvas, lv_color_hex(0x1A1A1A), LV_OPA_COVER);
    
    lv_draw_arc_dsc_t arc_dsc;
    lv_draw_arc_dsc_init(&arc_dsc);
    arc_dsc.color = color;
    arc_dsc.width = 5; // 아크 선 두께 조절
    
    // 56x56 기준 중심 (28, 28), 반지름 18
    // 상단이 오픈된 원호 (315도부터 225도까지)
    lv_canvas_draw_arc(canvas, 28, 28, 18, 315, 225, &arc_dsc);
    
    // 중앙 수직 바
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = color;
    line_dsc.width = 5;
    
    lv_point_t pts[2] = {{28, 9}, {28, 28}};
    lv_canvas_draw_line(canvas, pts, 2, &line_dsc);
}

// LED 작동 설정상태 표시 아이콘 드로잉 (56x56 최적화)
static void draw_led_state_icon(lv_obj_t * canvas, lv_color_t color) {
    lv_canvas_fill_bg(canvas, lv_color_hex(0x1A1A1A), LV_OPA_COVER);
    
    lv_draw_rect_dsc_t rect_dsc;
    lv_draw_rect_dsc_init(&rect_dsc);
    rect_dsc.bg_color = color;
    rect_dsc.bg_opa = LV_OPA_COVER;
    rect_dsc.border_width = 0;
    
    // 1. 다이오드 패키지 몸체 (중앙 소형 칩)
    lv_canvas_draw_rect(canvas, 16, 16, 23, 23, &rect_dsc);
    
    // 2. 좌우 리드 단자 전극 선
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = color;
    line_dsc.width = 3;
    lv_point_t pin_l[2] = {{5, 28}, {16, 28}};
    lv_canvas_draw_line(canvas, pin_l, 2, &line_dsc);
    lv_point_t pin_r[2] = {{39, 28}, {51, 28}};
    lv_canvas_draw_line(canvas, pin_r, 2, &line_dsc);

    // 3. 다이오드 중앙부 링 발광 코어 (하이드라이트 효과 연출)
    lv_draw_arc_dsc_t arc_dsc;
    lv_draw_arc_dsc_init(&arc_dsc);
    arc_dsc.color = lv_color_hex(0xFFFFFF); // 고정 흰색 광원
    arc_dsc.width = 3;
    // 56x56 중심 (28, 28) 반지름 6 아크
    lv_canvas_draw_arc(canvas, 28, 28, 6, 0, 360, &arc_dsc);
}

// 키 상태 (KEY STAT) 아이콘 드로잉 (56x56 최적화)
static void draw_key_icon(lv_obj_t * canvas, lv_color_t color) {
    lv_canvas_fill_bg(canvas, lv_color_hex(0x1A1A1A), LV_OPA_COVER);
    
    // 1. 열쇠 손잡이 (동그라미 머리, 중심 18, 28)
    lv_draw_arc_dsc_t arc_dsc;
    lv_draw_arc_dsc_init(&arc_dsc);
    arc_dsc.color = color;
    arc_dsc.width = 4;
    lv_canvas_draw_arc(canvas, 18, 28, 9, 0, 360, &arc_dsc);
    
    // 2. 열쇠 대 (가로축 바)
    lv_draw_line_dsc_t line_dsc;
    lv_draw_line_dsc_init(&line_dsc);
    line_dsc.color = color;
    line_dsc.width = 4;
    lv_point_t shaft[2] = {{27, 28}, {48, 28}};
    lv_canvas_draw_line(canvas, shaft, 2, &line_dsc);
    
    // 3. 열쇠 이빨 (2개 돌기)
    lv_point_t tooth1[2] = {{39, 28}, {39, 37}};
    lv_canvas_draw_line(canvas, tooth1, 2, &line_dsc);
    lv_point_t tooth2[2] = {{46, 28}, {46, 37}};
    lv_canvas_draw_line(canvas, tooth2, 2, &line_dsc);
}

// 랩타임 수동 터치 콜백
static void lap_click_event_cb(lv_event_t * e) {
    if (!is_lap_running) {
        is_lap_running = true;
        app_start_time_us = esp_timer_get_time();
    } else {
        uint64_t now = esp_timer_get_time();
        last_lap_time_us = now - app_start_time_us;
        if (lap_count < 3) {
            lap_times_us[lap_count] = last_lap_time_us;
        }
        lap_count++;
        app_start_time_us = now; // 새로운 랩 시작
    }
}

// 속도 라벨 5회 연속 클릭 콜백 (시뮬레이터 모드 수동 전환)
static void speed_click_event_cb(lv_event_t * e) {
    uint64_t now_ms = esp_timer_get_time() / 1000;
    if (now_ms - last_speed_touch_time_ms < 1000) {
        speed_touch_count++;
    } else {
        speed_touch_count = 1;
    }
    last_speed_touch_time_ms = now_ms;

    if (speed_touch_count >= 5) {
        is_sim_mode_forced = !is_sim_mode_forced;
        speed_touch_count = 0;
        ESP_LOGI(TAG, "Simulator mode toggled to: %s", is_sim_mode_forced ? "ON" : "OFF");
        
        // 시뮬레이터로 진입할 때 변수 초기화 수행 (Zero Division 및 튀는 동작 예방)
        if (is_sim_mode_forced) {
            current_rpm = 800;
            current_speed = 0;
            current_gear = 1;
            is_accelerating = true;
        }
    }
}

// LED 설정 모달 및 밝기 연동 콜백
static void btn_led_close_cb(lv_event_t * e) {
    // 설정 모달을 닫는 확정 순간 NVS 플래시 메모리에 일괄 커밋
    save_led_settings();
    if (led_modal_panel) {
        lv_obj_del(led_modal_panel);
        led_modal_panel = NULL;
    }
}

static void led_config_change_cb(lv_event_t * e) {
    if (sw_led_enable) {
        opt_led_enabled = lv_obj_has_state(sw_led_enable, LV_STATE_CHECKED);
    }
    if (slider_led_brightness) {
        int percent = lv_slider_get_value(slider_led_brightness);
        // 0~100% 값을 0~127 스케일로 정밀 변환 매핑
        opt_led_brightness = (percent * 127) / 100;
        if (opt_led_brightness < 5) opt_led_brightness = 5; // 최소 켜짐 보장
    }
}

// 기어 단수를 누르면 호출되는 설정 모달 오픈 콜백
static void gear_click_event_cb(lv_event_t * e) {
    if (led_modal_panel != NULL) return; // 중복 팝업 차단

    // 모달 반투명 뒷배경
    led_modal_panel = lv_obj_create(ui_screen1);
    lv_obj_set_size(led_modal_panel, 1024, 600);
    lv_obj_center(led_modal_panel);
    lv_obj_set_style_bg_color(led_modal_panel, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(led_modal_panel, LV_OPA_70, 0);
    lv_obj_set_style_border_opa(led_modal_panel, 0, 0);
    lv_obj_clear_flag(led_modal_panel, LV_OBJ_FLAG_SCROLLABLE);

    // 모달 설정창 바디
    lv_obj_t * dialog = lv_obj_create(led_modal_panel);
    lv_obj_set_size(dialog, 460, 320);
    lv_obj_center(dialog);
    lv_obj_set_style_bg_color(dialog, lv_color_hex(0x1F1F1F), 0);
    lv_obj_set_style_border_color(dialog, lv_color_hex(0x3B3B3B), 0);
    lv_obj_set_style_border_width(dialog, 3, 0);
    lv_obj_set_style_radius(dialog, 12, 0);
    lv_obj_clear_flag(dialog, LV_OBJ_FLAG_SCROLLABLE);

    // 설정창 대제목
    lv_obj_t * title = lv_label_create(dialog);
    lv_label_set_text(title, "LED STRIP CONFIGURATION");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    // 1. LED 활성 여부 라벨 & 스위치
    lv_obj_t * lbl_sw = lv_label_create(dialog);
    lv_label_set_text(lbl_sw, "LED Shift Light System");
    lv_obj_set_style_text_color(lbl_sw, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(lbl_sw, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl_sw, LV_ALIGN_TOP_LEFT, 30, 70);

    sw_led_enable = lv_switch_create(dialog);
    lv_obj_align(sw_led_enable, LV_ALIGN_TOP_RIGHT, -30, 65);
    if (opt_led_enabled) {
        lv_obj_add_state(sw_led_enable, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(sw_led_enable, led_config_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // 2. LED 동작 밝기(0~100%) 라벨 & 슬라이더
    lv_obj_t * lbl_slider = lv_label_create(dialog);
    lv_label_set_text(lbl_slider, "Maximum LED Brightness");
    lv_obj_set_style_text_color(lbl_slider, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(lbl_slider, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl_slider, LV_ALIGN_TOP_LEFT, 30, 130);

    slider_led_brightness = lv_slider_create(dialog);
    lv_obj_set_size(slider_led_brightness, 380, 15);
    lv_obj_align(slider_led_brightness, LV_ALIGN_TOP_MID, 0, 165);
    lv_slider_set_range(slider_led_brightness, 5, 100); // 5%~100% 범위 지정
    int current_pct = (opt_led_brightness * 100) / 127;
    lv_slider_set_value(slider_led_brightness, current_pct, LV_ANIM_OFF);
    lv_obj_add_event_cb(slider_led_brightness, led_config_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // 3. 닫기 버튼
    lv_obj_t * btn_close = lv_btn_create(dialog);
    lv_obj_set_size(btn_close, 140, 45);
    lv_obj_align(btn_close, LV_ALIGN_BOTTOM_MID, 0, -15);
    lv_obj_t * lbl_close = lv_label_create(btn_close);
    lv_label_set_text(lbl_close, "CLOSE");
    lv_obj_set_style_text_font(lbl_close, &lv_font_montserrat_14, 0);
    lv_obj_center(lbl_close);
    lv_obj_add_event_cb(btn_close, btn_led_close_cb, LV_EVENT_CLICKED, NULL);
}

// RPM 설정 모달 관련 콜백 및 처리
static void btn_rpm_close_cb(lv_event_t * e) {
    // 모달창이 닫히는 최종 확정 순간 NVS 플래시에 모든 스케일 값 영구 저장
    save_led_settings();
    if (rpm_modal_panel) {
        lv_obj_del(rpm_modal_panel);
        rpm_modal_panel = NULL;
    }
}

static void rpm_config_change_cb(lv_event_t * e) {
    if (slider_start_rpm && lbl_val_start_rpm) {
        // 슬라이더 조작 값(5~30)에 100을 곱해 500~3000 RPM 범위 생성 (100단위)
        opt_start_rpm = lv_slider_get_value(slider_start_rpm) * 100;
        lv_label_set_text_fmt(lbl_val_start_rpm, "LED Start RPM: %d RPM", opt_start_rpm);
    }
    if (slider_max_led_rpm && lbl_val_max_led_rpm) {
        // 슬라이더 조작 값(35~75)에 100을 곱해 3500~7500 RPM 범위 생성 (100단위)
        opt_max_led_rpm = lv_slider_get_value(slider_max_led_rpm) * 100;
        lv_label_set_text_fmt(lbl_val_max_led_rpm, "LED Full RPM: %d RPM", opt_max_led_rpm);
    }
    if (slider_shift_rpm && lbl_val_shift_rpm) {
        // 슬라이더 조작 값(40~80)에 100을 곱해 4000~8000 RPM 범위 생성 (100단위)
        opt_shift_rpm = lv_slider_get_value(slider_shift_rpm) * 100;
        lv_label_set_text_fmt(lbl_val_shift_rpm, "Shift Alert RPM: %d RPM", opt_shift_rpm);
    }
}

// RPM 수치 라벨 클릭 시 설정창을 여는 이벤트 
static void rpm_click_event_cb(lv_event_t * e) {
    if (rpm_modal_panel != NULL) return; // 중복 팝업 방지

    // 모달 반투명 뒷배경
    rpm_modal_panel = lv_obj_create(ui_screen1);
    lv_obj_set_size(rpm_modal_panel, 1024, 600);
    lv_obj_center(rpm_modal_panel);
    lv_obj_set_style_bg_color(rpm_modal_panel, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(rpm_modal_panel, LV_OPA_70, 0);
    lv_obj_set_style_border_opa(rpm_modal_panel, 0, 0);
    lv_obj_clear_flag(rpm_modal_panel, LV_OBJ_FLAG_SCROLLABLE);

    // 모달 설정창 본체 (세로 크기를 410으로 늘려 3종 슬라이더 여유롭게 배치)
    lv_obj_t * dialog = lv_obj_create(rpm_modal_panel);
    lv_obj_set_size(dialog, 460, 410);
    lv_obj_center(dialog);
    lv_obj_set_style_bg_color(dialog, lv_color_hex(0x1F1F1F), 0);
    lv_obj_set_style_border_color(dialog, lv_color_hex(0x3B3B3B), 0);
    lv_obj_set_style_border_width(dialog, 3, 0);
    lv_obj_set_style_radius(dialog, 12, 0);
    lv_obj_clear_flag(dialog, LV_OBJ_FLAG_SCROLLABLE);

    // 제목
    lv_obj_t * title = lv_label_create(dialog);
    lv_label_set_text(title, "RPM LIMIT & SCALE CONFIG");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    // 1. LED 시작 RPM 설정 피드백 라벨 & 슬라이더
    lbl_val_start_rpm = lv_label_create(dialog);
    lv_label_set_text_fmt(lbl_val_start_rpm, "LED Start RPM: %d RPM", opt_start_rpm);
    lv_obj_set_style_text_color(lbl_val_start_rpm, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(lbl_val_start_rpm, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl_val_start_rpm, LV_ALIGN_TOP_LEFT, 30, 70);

    slider_start_rpm = lv_slider_create(dialog);
    lv_obj_set_size(slider_start_rpm, 380, 15);
    lv_obj_align(slider_start_rpm, LV_ALIGN_TOP_MID, 0, 105);
    lv_slider_set_range(slider_start_rpm, 5, 30); // 500 ~ 3000 RPM (5~30 범위 지정)
    lv_slider_set_value(slider_start_rpm, opt_start_rpm / 100, LV_ANIM_OFF);
    lv_obj_add_event_cb(slider_start_rpm, rpm_config_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // 2. LED 꽉 참 RPM 설정 피드백 라벨 & 슬라이더 (신설)
    lbl_val_max_led_rpm = lv_label_create(dialog);
    lv_label_set_text_fmt(lbl_val_max_led_rpm, "LED Full RPM: %d RPM", opt_max_led_rpm);
    lv_obj_set_style_text_color(lbl_val_max_led_rpm, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(lbl_val_max_led_rpm, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl_val_max_led_rpm, LV_ALIGN_TOP_LEFT, 30, 140);

    slider_max_led_rpm = lv_slider_create(dialog);
    lv_obj_set_size(slider_max_led_rpm, 380, 15);
    lv_obj_align(slider_max_led_rpm, LV_ALIGN_TOP_MID, 0, 175);
    lv_slider_set_range(slider_max_led_rpm, 35, 75); // 3500 ~ 7500 RPM (35~75 범위 지정)
    lv_slider_set_value(slider_max_led_rpm, opt_max_led_rpm / 100, LV_ANIM_OFF);
    lv_obj_add_event_cb(slider_max_led_rpm, rpm_config_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // 3. 변속 타이밍 반짝임 RPM 설정 피드백 라벨 & 슬라이더
    lbl_val_shift_rpm = lv_label_create(dialog);
    lv_label_set_text_fmt(lbl_val_shift_rpm, "Shift Alert RPM: %d RPM", opt_shift_rpm);
    lv_obj_set_style_text_color(lbl_val_shift_rpm, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(lbl_val_shift_rpm, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl_val_shift_rpm, LV_ALIGN_TOP_LEFT, 30, 210);

    slider_shift_rpm = lv_slider_create(dialog);
    lv_obj_set_size(slider_shift_rpm, 380, 15);
    lv_obj_align(slider_shift_rpm, LV_ALIGN_TOP_MID, 0, 245);
    lv_slider_set_range(slider_shift_rpm, 40, 80); // 4000 ~ 8000 RPM (40~80 범위 지정)
    lv_slider_set_value(slider_shift_rpm, opt_shift_rpm / 100, LV_ANIM_OFF);
    lv_obj_add_event_cb(slider_shift_rpm, rpm_config_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    // 4. 닫기 버튼 (세로 증가에 맞춰 맨 아래에 자동 배치)
    lv_obj_t * btn_close = lv_btn_create(dialog);
    lv_obj_set_size(btn_close, 140, 45);
    lv_obj_align(btn_close, LV_ALIGN_BOTTOM_MID, 0, -15);
    lv_obj_t * lbl_close = lv_label_create(btn_close);
    lv_label_set_text(lbl_close, "CLOSE");
    lv_obj_set_style_text_font(lbl_close, &lv_font_montserrat_14, 0);
    lv_obj_center(lbl_close);
    lv_obj_add_event_cb(btn_close, btn_rpm_close_cb, LV_EVENT_CLICKED, NULL);
}

// 실시간 시뮬레이션 및 데이터 업데이트 타이머
static void dashboard_sim_timer_cb(lv_timer_t * timer) {
    // 투카 5단 기어비 정의
    const float gear_ratios[] = {0.0f, 3.462f, 2.053f, 1.393f, 1.061f, 0.837f};
    const float final_drive = 4.056f;
    const float tire_circumference = 2.0046f; // 최고속도 248 km/h @ 7000 rpm (5단) 기준 타이어 둘레

    int throttle = 0;
    bool ac_active = false;
    bool eng_check_active = false;
    bool engine_on_active = false; // 엔진 시동 상태 변수
    int coolant_temp = 30;
    bool key_active = false;

    if (is_sim_mode_forced) {
        // 시뮬레이터 모드 작동
        if (is_accelerating) {
            current_rpm += 120; 

            if (current_rpm >= 6800) {
                if (current_gear < 5) {
                    float old_ratio = gear_ratios[current_gear];
                    current_gear++;
                    float new_ratio = gear_ratios[current_gear];
                    current_rpm = (int)((float)current_rpm * new_ratio / old_ratio);
                } else {
                    is_accelerating = false;
                }
            }

            if (current_gear >= 1 && current_gear <= 5) {
                float ratio = gear_ratios[current_gear];
                current_speed = (int)((current_rpm * 60.0f * tire_circumference) / (1000.0f * ratio * final_drive));
            }
        } else {
            current_speed -= 3;
            if (current_speed < 0) current_speed = 0;

            if (current_gear >= 1 && current_gear <= 5) {
                float ratio = gear_ratios[current_gear];
                current_rpm = (int)((current_speed * 1000.0f * ratio * final_drive) / (60.0f * tire_circumference));

                if (current_rpm < 1800 && current_gear > 1) {
                    float old_ratio = gear_ratios[current_gear];
                    current_gear--;
                    float new_ratio = gear_ratios[current_gear];
                    current_rpm = (int)((float)current_rpm * new_ratio / old_ratio);
                }
            }

            if (current_speed <= 5) {
                current_gear = 1;
                current_rpm = 800;
                current_speed = 0;
                is_accelerating = true;
            }
        }

        throttle = is_accelerating ? 100 : 0;
        ac_active = ((virtual_sec % 14) < 7);
        eng_check_active = (current_rpm >= 6000) && (virtual_tick_cnt < 10);
        engine_on_active = (current_rpm > 400); // 400 RPM 이상이면 시동 온 시뮬레이션
        
        // 냉각수 온도 시뮬레이션 (서서히 상승하여 88~92도 사이클링)
        static int sim_coolant = 30;
        static uint64_t last_coolant_update = 0;
        uint64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - last_coolant_update > 2000) {
            last_coolant_update = now_ms;
            if (sim_coolant < 90) {
                sim_coolant++;
            }
        }
        coolant_temp = sim_coolant;
        key_active = true;
    } else {
        // 실제 CAN 모드 작동 (디폴트)
        current_rpm = can_decoded_rpm;
        current_speed = can_decoded_speed;
        throttle = can_decoded_tps;
        ac_active = can_decoded_ac_comp;
        eng_check_active = can_decoded_eng_check;
        engine_on_active = can_decoded_engine_on;
        coolant_temp = can_decoded_coolant;
        key_active = can_decoded_key_stat;
        current_gear = estimate_gear(current_speed, current_rpm);
    }

    // UI 컴포넌트 데이터 반영
    lv_bar_set_value(uic_RpmBar, current_rpm, LV_ANIM_OFF);
    lv_bar_set_value(uic_ThrottleBar, throttle, LV_ANIM_OFF);

    lv_label_set_text_fmt(uic_Rpm_indic, "%d", current_rpm);
    lv_label_set_text_fmt(uic_speed_indic, "%d", current_speed);

    // 속도와 RPM기반으로 실시간 유추된 기어를 표시 (추측불가/정차 시 N 표시 포함)
    int estimated = (!is_sim_mode_forced) ? current_gear : estimate_gear(current_speed, current_rpm);
    if (estimated == 0) {
        lv_label_set_text(uic_gear_indic, "N");
    } else {
        lv_label_set_text_fmt(uic_gear_indic, "%d", estimated);
    }

    // 랩타임 에뮬레이션 (수동 터치로 온전히 제어됨)
    uint64_t current_lap_us = 0;
    if (is_lap_running) {
        uint64_t now = esp_timer_get_time();
        current_lap_us = now - app_start_time_us;
    }

    char lap_buf[32];
    format_time_ms(lap_buf, current_lap_us);
    lv_label_set_text(uic_Laptime, lap_buf);

    if (last_lap_time_us > 0) {
        char last_lap_buf[32];
        format_time_ms(last_lap_buf, last_lap_time_us);
        lv_label_set_text(uic_LastTime, last_lap_buf);
    } else {
        lv_label_set_text(uic_LastTime, "00:00.000");
    }

    // 시간 내부 연산 시뮬레이션 (동적 캔버스 깜빡임 타이머 동조용)
    virtual_tick_cnt++;
    if (virtual_tick_cnt >= 20) {
        virtual_tick_cnt = 0;
        virtual_sec++;
        if (virtual_sec >= 60) {
            virtual_sec = 0;
        }
    }

    // 우상단 대형 TPS 스로틀 포지션 라벨 실시간 업데이트
    if (lbl_tps) {
        lv_label_set_text_fmt(lbl_tps, "TPS %d%%", throttle);
    }

    // 냉각수 온도 라벨 실시간 업데이트 (TPS 바로 왼쪽에 배치됨)
    if (lbl_coolant) {
        lv_label_set_text_fmt(lbl_coolant, "%d C", coolant_temp);
    }

    // 인디케이터 모사 (상태 변화 시에만 그리기 수행하여 CPU 부하 및 Task WDT 방지)
    static bool last_eng_check_active = false;
    static bool last_ac_active = false;
    static bool last_opt_led_enabled = false;
    static bool last_key_active = false;
    static bool first_run = true;

    if (check_icon_canvas) {
        if (first_run || eng_check_active != last_eng_check_active) {
            last_eng_check_active = eng_check_active;
            if (eng_check_active) {
                draw_engine_check_icon(check_icon_canvas, lv_color_hex(0xFF5500));
            } else {
                draw_engine_check_icon(check_icon_canvas, lv_color_hex(0x1A1A1A));
            }
        }
    }

    if (ac_icon_canvas) {
        if (first_run || ac_active != last_ac_active) {
            last_ac_active = ac_active;
            if (ac_active) {
                draw_snowflake(ac_icon_canvas, lv_color_hex(0x00D9FF));
            } else {
                draw_snowflake(ac_icon_canvas, lv_color_hex(0x333333));
            }
        }
    }

    static bool last_engine_on_active = false;
    if (engine_icon_canvas) {
        if (first_run || engine_on_active != last_engine_on_active) {
            last_engine_on_active = engine_on_active;
            if (engine_on_active) {
                draw_engine_on_icon(engine_icon_canvas, lv_color_hex(0x00FF00)); // 엔진 구동 중 (초록색)
            } else {
                draw_engine_on_icon(engine_icon_canvas, lv_color_hex(0x333333)); // 엔진 미구동 (회색)
            }
        }
    }

    // 네 번째 인디케이터 LED 작동 설정상태 갱신 (활성 시 민트색 / 비활성 시 어두운 회색)
    if (led_state_canvas) {
        if (first_run || opt_led_enabled != last_opt_led_enabled) {
            last_opt_led_enabled = opt_led_enabled;
            if (opt_led_enabled) {
                draw_led_state_icon(led_state_canvas, lv_color_hex(0x00FF88));
            } else {
                draw_led_state_icon(led_state_canvas, lv_color_hex(0x333333));
            }
        }
    }

    // 다섯 번째 인디케이터 키 상태 갱신 (ON일 때 노란색 / OFF일 때 어두운 회색)
    if (key_icon_canvas) {
        if (first_run || key_active != last_key_active) {
            last_key_active = key_active;
            if (key_active) {
                draw_key_icon(key_icon_canvas, lv_color_hex(0xFFCC00));
            } else {
                draw_key_icon(key_icon_canvas, lv_color_hex(0x333333));
            }
        }
    }

    first_run = false;

    // WS2812B 8구 LED STRIP 제어 (ON/OFF 상태, 가변 시작/꽉참/변속 RPM 한계값 유연 매핑)
    if (led_strip_dev) {
        if (!opt_led_enabled) {
            // 시스템 OFF 시 상시 소등
            led_strip_clear(led_strip_dev);
            led_strip_refresh(led_strip_dev);
        } else if (current_rpm >= opt_shift_rpm) {
            // 가변 쉬프트 업 변속 타이밍 도달 (opt_shift_rpm 이상): 전체 보라색 점멸 (사용자 설정 밝기 적용)
            static bool toggle = false;
            toggle = !toggle;
            if (toggle) {
                for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
                    led_strip_set_pixel(led_strip_dev, i, opt_led_brightness, 0, opt_led_brightness);
                }
            } else {
                led_strip_clear(led_strip_dev);
            }
            led_strip_refresh(led_strip_dev);
        } else {
            // RPM 비례 차오름 (opt_start_rpm ~ opt_max_led_rpm 독립 범위 가변 매핑)
            int range = opt_max_led_rpm - opt_start_rpm;
            if (range <= 0) range = 1; // 안전 나눗셈 분모 예방

            int raw_level = (current_rpm - opt_start_rpm) * 8 / range;
            if (raw_level < 0) raw_level = 0;
            if (raw_level > 8) raw_level = 8; // opt_max_led_rpm을 넘어선 경우 8구 가득 점등 대기 유지

            // EMA 스무딩 필터 적용 - 징검다리 스킵 및 널뛰기 방지
            static float smoothed_level = 0.0f;
            smoothed_level = (smoothed_level * 0.6f) + ((float)raw_level * 0.4f);
            
            int level = (int)(smoothed_level + 0.5f);
            if (level > 8) level = 8;

            for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
                int target_idx = LED_STRIP_NUM_LEDS - 1 - i; // 역순 매핑 (우측 7번 ➡️ 좌측 0번)
                if (i < level) {
                    if (i < 3) {
                        // 처음 켜지는 3구 (7, 6, 5번 LED): 초록색 (G: 설정 밝기)
                        led_strip_set_pixel(led_strip_dev, target_idx, 0, opt_led_brightness, 0);
                    } else if (i < 6) {
                        // 중간 켜지는 3구 (4, 3, 2번 LED): 주황색 (R: 설정 밝기, G: 설정 밝기 / 2)
                        led_strip_set_pixel(led_strip_dev, target_idx, opt_led_brightness, opt_led_brightness / 2, 0);
                    } else {
                        // 마지막 켜지는 2구 (1, 0번 LED): 빨간색 (R: 설정 밝기)
                        led_strip_set_pixel(led_strip_dev, target_idx, opt_led_brightness, 0, 0);
                    }
                } else {
                    led_strip_set_pixel(led_strip_dev, target_idx, 0, 0, 0);
                }
            }
            led_strip_refresh(led_strip_dev);
        }
    }
}

// WS2812B 하드웨어 초기화 
static void init_led_strip(void) {
    /* LED 스트립 하드웨어 기초 정보 설정 */
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = LED_STRIP_NUM_LEDS,
        .led_pixel_format = LED_PIXEL_FORMAT_GRB, // WS2812B 기본 데이터 GRB 순서
        .led_model = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };

    /* RMT 드라이브 클럭 및 세팅 구성 */
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10000000, // RMT 해상도 10MHz
        .flags.with_dma = false,
    };

    esp_err_t err = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip_dev);
    if (err == ESP_OK) {
        led_strip_clear(led_strip_dev);
        ESP_LOGI(TAG, "WS2812B 8-LED Shift Indicator Initialized on GPIO6");
    } else {
        ESP_LOGE(TAG, "Failed to initialize WS2812B LED strip: %s", esp_err_to_name(err));
    }
}

// 커스텀 위젯 및 터치 이벤트 추가 셋업
static void init_custom_dashboard_features(void) {
    // Allocate canvas buffers in PSRAM to free up Internal SRAM and prevent memory allocation failures
    ac_icon_buf = heap_caps_malloc(ICON_SIZE * ICON_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    engine_icon_buf = heap_caps_malloc(ICON_SIZE * ICON_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    check_icon_buf = heap_caps_malloc(ICON_SIZE * ICON_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    led_state_buf = heap_caps_malloc(ICON_SIZE * ICON_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    key_icon_buf = heap_caps_malloc(ICON_SIZE * ICON_SIZE * sizeof(lv_color_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (!ac_icon_buf || !engine_icon_buf || !check_icon_buf || !led_state_buf || !key_icon_buf) {
        ESP_LOGE(TAG, "Failed to allocate PSRAM canvas buffers!");
        return;
    }

    is_engine_started = true;
    startup_time_ms = esp_log_timestamp();

    // 1. 왼쪽 위 인디케이터 컨테이너 생성 (크기 360x75로 재조정하여 5개 아이콘 콤팩트 배치)
    lv_obj_t * indicator_panel = lv_obj_create(ui_screen1);
    lv_obj_set_size(indicator_panel, 360, 75);
    lv_obj_set_x(indicator_panel, 20);
    lv_obj_set_y(indicator_panel, 35); // 전체 밸런스에 맞추어 y축 하향조정
    lv_obj_set_align(indicator_panel, LV_ALIGN_TOP_LEFT);
    lv_obj_set_style_bg_opa(indicator_panel, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(indicator_panel, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(indicator_panel, 0, 0);
    lv_obj_clear_flag(indicator_panel, LV_OBJ_FLAG_SCROLLABLE);

    // ENGINE ON 캔버스 생성 및 초기화 (56x56 사이즈 적용)
    engine_icon_canvas = lv_canvas_create(indicator_panel);
    lv_canvas_set_buffer(engine_icon_canvas, engine_icon_buf, ICON_SIZE, ICON_SIZE, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(engine_icon_canvas, LV_ALIGN_LEFT_MID, 10, 0);
    draw_engine_on_icon(engine_icon_canvas, lv_color_hex(0x00FF00));

    // A/C COMP 캔버스 생성 및 초기화 (56x56 사이즈 적용)
    ac_icon_canvas = lv_canvas_create(indicator_panel);
    lv_canvas_set_buffer(ac_icon_canvas, ac_icon_buf, ICON_SIZE, ICON_SIZE, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(ac_icon_canvas, LV_ALIGN_LEFT_MID, 78, 0);
    draw_snowflake(ac_icon_canvas, lv_color_hex(0x333333));

    // ENG CHECK 캔버스 생성 및 초기화 (56x56 사이즈 적용)
    check_icon_canvas = lv_canvas_create(indicator_panel);
    lv_canvas_set_buffer(check_icon_canvas, check_icon_buf, ICON_SIZE, ICON_SIZE, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(check_icon_canvas, LV_ALIGN_LEFT_MID, 146, 0);
    draw_engine_check_icon(check_icon_canvas, lv_color_hex(0x333333));

    // LED STATE (네 번째 아이콘) 캔버스 생성 및 초기화 (56x56 사이즈 적용)
    led_state_canvas = lv_canvas_create(indicator_panel);
    lv_canvas_set_buffer(led_state_canvas, led_state_buf, ICON_SIZE, ICON_SIZE, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(led_state_canvas, LV_ALIGN_LEFT_MID, 214, 0);
    if (opt_led_enabled) {
        draw_led_state_icon(led_state_canvas, lv_color_hex(0x00FF88));
    } else {
        draw_led_state_icon(led_state_canvas, lv_color_hex(0x333333));
    }

    // KEY STAT (다섯 번째 아이콘) 캔버스 생성 및 초기화 (56x56 사이즈 적용)
    key_icon_canvas = lv_canvas_create(indicator_panel);
    lv_canvas_set_buffer(key_icon_canvas, key_icon_buf, ICON_SIZE, ICON_SIZE, LV_IMG_CF_TRUE_COLOR);
    lv_obj_align(key_icon_canvas, LV_ALIGN_LEFT_MID, 282, 0);
    draw_key_icon(key_icon_canvas, lv_color_hex(0x333333));

    // 2. 오른쪽 위 스로틀 포지션(TPS) 라벨 생성 (시각 라벨 대체, Montserrat-48 대형화 적용)
    lbl_tps = lv_label_create(ui_screen1);
    lv_label_set_text(lbl_tps, "TPS 0%");
    lv_obj_set_style_text_font(lbl_tps, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(lbl_tps, lv_color_hex(0x00FF88), 0);
    lv_obj_set_x(lbl_tps, -20);
    lv_obj_set_y(lbl_tps, 40);
    lv_obj_set_align(lbl_tps, LV_ALIGN_TOP_RIGHT);

    // 2-2. 냉각수 온도 라벨 생성 (TPS 100% 팽창에 따른 겹침 방지 - 적정 거리 배치)
    lbl_coolant = lv_label_create(ui_screen1);
    lv_label_set_text(lbl_coolant, "30 C");
    lv_obj_set_style_text_font(lbl_coolant, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(lbl_coolant, lv_color_hex(0x00D9FF), 0);
    lv_obj_set_x(lbl_coolant, -250); // 아주 살짝 왼쪽으로 이동하여 겹침 여유 확보
    lv_obj_set_y(lbl_coolant, 40);
    lv_obj_set_align(lbl_coolant, LV_ALIGN_TOP_RIGHT);


    // 3. 랩타임 클릭 이벤트 추가
    if (uic_Laptime) {
        lv_obj_add_flag(uic_Laptime, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(uic_Laptime, lap_click_event_cb, LV_EVENT_CLICKED, NULL);
    }
    extern lv_obj_t * ui_panel4;
    if (ui_panel4) {
        lv_obj_add_flag(ui_panel4, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(ui_panel4, lap_click_event_cb, LV_EVENT_CLICKED, NULL);
    }

    // 5. 기어단수 인디케이터 터치 이벤트 추가 (설정 윈도우 모달 오픈용)
    if (uic_gear_indic) {
        lv_obj_add_flag(uic_gear_indic, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(uic_gear_indic, gear_click_event_cb, LV_EVENT_CLICKED, NULL);
    }

    // 7. RPM 숫자 표시기 터치 이벤트 추가 (RPM 리밋/스케일 설정 모달 오픈용)
    if (uic_Rpm_indic) {
        lv_obj_add_flag(uic_Rpm_indic, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(uic_Rpm_indic, rpm_click_event_cb, LV_EVENT_CLICKED, NULL);
    }

    // 8. 속도 숫자 표시기 터치 이벤트 추가 (5회 연속 터치 시 시뮬레이션 모드 전환)
    if (uic_speed_indic) {
        lv_obj_add_flag(uic_speed_indic, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(uic_speed_indic, speed_click_event_cb, LV_EVENT_CLICKED, NULL);
    }
    extern lv_obj_t * ui_panel3;
    if (ui_panel3) {
        lv_obj_add_flag(ui_panel3, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(ui_panel3, speed_click_event_cb, LV_EVENT_CLICKED, NULL);
    }

    // 4. 하드웨어 LED 스트립 시작
    init_led_strip();
}

// 3. 화면 UI 그리기
void init_tusdash_ui(void) {
    // empty - SquareLine UI is created through ui_init()
}

// 4. 제일 처음 실행되는 메인
void app_main(void) {
    ESP_LOGI(TAG, "TusDash Super Light Booting...");

    // 0. NVS 비휘발성 플래시 파티션 활성화
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 0-1. NVS에 저장되어 있는 LED 스위치 및 밝기 값 세팅 복원
    load_led_settings();

    // 디스플레이 켜고, 터치 켜고, CH422G 칩 세팅하는 
    // Waveshare의 마법의 함수!
    waveshare_esp32_s3_rgb_lcd_init(); 
    
    // 백라이트 ON
    wavesahre_rgb_lcd_bl_on(); 

    // CAN 통신 시작
    setup_can_bus();

    // 화면(LVGL) 그릴 때는 무조건 Lock을 걸어야 에러가 안 나!
    if (lvgl_port_lock(-1)) {
        ui_init();
        init_custom_dashboard_features();
        app_start_time_us = esp_timer_get_time();
        // LVGL 타이머로 시뮬레이션 콜백 등록 (50ms 주기)
        lv_timer_create(dashboard_sim_timer_cb, 50, NULL);
        lvgl_port_unlock();
    }
}