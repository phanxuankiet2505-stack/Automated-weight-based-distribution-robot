/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Hx711.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#include <stdio.h>
#include "string.h"
#include "math.h"
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ================= SPEED CONTROL (m/s) =================
#define WHEEL_DIAMETER   0.08f        // m
#define WHEEL_CIRC       (3.1415926f * WHEEL_DIAMETER)

volatile float targetSpeed_ms = 0.2f;     // m/s
volatile float targetSpeed_rpm = 0.0f;
//---------------------------------------------------------

volatile int32_t encR = 0;
volatile int32_t encL = 0;
volatile uint16_t adc_dma_val[7];   // Mảng chứa giá trị ADC đọc được
volatile uint16_t cam0, cam1, cam2, cam3, cam4, cam5, cam6;   // Dễ theo dõi trên Watch
volatile int32_t last_encL = 0;
volatile int32_t last_encR = 0;
volatile float speedL = 0;
volatile int16_t pwmL = 0;
volatile int16_t pwmR = 0;
volatile int32_t correction_line = 0;
volatile int duty = 0;
volatile uint32_t last = 0;
volatile uint32_t encoder_cpl = 1320;       // 330 xung/vòng TRỤC RA (đã tính hộp số)
      // 50 ms
volatile uint16_t sensor_val[7];
volatile uint8_t line[7];   // 1 = trắng, 0 = đen
volatile uint16_t threshold = 2000; // tùy cảm biến, bạn test
volatile float weight = 0;
volatile uint8_t load_stop_done = 0;   // đã dừng để nhận hàng lần này chưa?
volatile int force_left = 0;
volatile int force_right = 0;
volatile int stop = 0;
volatile int error_line = 0;
static uint8_t no_line_count = 0;
//Motion profile
volatile int8_t decrease_1 = 1;
volatile int8_t decrease_2 = 1;
volatile int8_t decrease_3 = 1;
//Uart
volatile char tx_buffer[20] = "0\n";
volatile int32_t doc_XE = 0;
volatile uint8_t uart_tx_done = 1;
volatile int32_t docL = 0;
volatile int32_t docR = 0;
//----------------------------
float dt_speed = 0.02;
float dt_position = 1;
volatile float sample_time = 0.1;
//---------------------------------

volatile uint8_t  object_detect = 0;   // đã phát hiện có vật chưa
volatile uint32_t          detect_time   = 0;   // thời điểm phát hiện vật


//PID cho dongco
/*float Kp_speed_left = 0.846; //0.55 or 1.5
float Ki_speed_left = 0.3054;  //0.5, 0.28 
float Kd_speed_left = 0.0;  //0.003

float Kp_speed_right = 1.08; //1
float Ki_speed_right = 1.645;  //0.5, 0.18
float Kd_speed_right = 0.0; //0.004
float Kp_speed_left = 0.346; //0.55 or 1.5
float Ki_speed_left = 0.1054;  //0.5, 0.28 
float Kd_speed_left = 0.0;  //0.003

float Kp_speed_right = 0.78; //1
float Ki_speed_right = 0.445;  //0.5, 0.18
float Kd_speed_right = 0.0; //0.004 */
float Kp_speed_left  = 3.0;
float Ki_speed_left  = 18.5f; //12,5
float Kd_speed_left  = 0.0f;

float Kp_speed_right = 3.0;
float Ki_speed_right = 18.29f; //12.29
float Kd_speed_right = 0.0f;


float integralL_speed = 0;
float last_errorL_speed = 0;

float integralR_speed = 0;
float last_errorR_speed = 0;


float vIntL = 0, vIntR = 0;
float vLastErrL = 0, vLastErrR = 0;

// Dùng cho tính tốc độ theo delta encoder
static int32_t last_encL_speed = 0;
static int32_t last_encR_speed = 0;
// tốc độ mong muốn
volatile float targetSpeedL = 145;// ví dụ tốc độ cơ bản 143
volatile float targetSpeedR = 145;

typedef enum
{
    LS_LINE_FOLLOW = 0,   // Dò line bình thường
    LS_TURN_LEFT,         // Ép rẽ trái
    LS_TURN_RIGHT,        // Ép rẽ phải
    LS_STOP_WAIT_WEIGHT,  // Dừng, chờ tải (loadcell)
    LS_STOP_WAIT_SIGNAL   // Dừng, chờ tín hiệu khác (nút nhấn, UART, v.v.)
} LineState;
LineState line_state = LS_LINE_FOLLOW;

uint16_t cam_raw[7];  // ADC đọc trực tiếp
uint16_t cam_min[7] = {177,158,161,162,152,172,187};
uint16_t cam_max[7] = {4095,4095,4095,4095,4095,4095,4095};

uint16_t cam_norm[7]; // 0 → 1000
//PID cho line
float Kp = 1.5;  //1.8
float Ki = 0.0;
float Kd = 0.5;  //0.3, 2.4

float integral = 0;
float last_error = 0;
volatile int left_speed = 0;
volatile int right_speed = 0;
void chieu_thuan_dongco_trai(){
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,1);
	HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,0);
}
void chieu_thuan_dongco_phai(){
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,1);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,0);
}
void stop_dongco(){
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, 0);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
}
void chay_thang()
{
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 240);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 240);
}

int32_t read_encoder_right()  // TIM2
{
    int32_t cnt = __HAL_TIM_GET_COUNTER(&htim2);
     if(cnt > 32767) cnt -= 65536;  // chuyển từ dạng unsigned sang signed
    return -cnt; 
}

int32_t read_encoder_left()    // TIM4
{
    int32_t cnt = __HAL_TIM_GET_COUNTER(&htim4);
    return cnt;
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    if(hadc->Instance == ADC1)
    {
        cam0 = adc_dma_val[0];   // PA1 (ADC1_IN1)
        cam1 = adc_dma_val[1];   // PA2 (ADC1_IN2)
        cam2 = adc_dma_val[2];   // PA3 (ADC1_IN3)
        cam3 = adc_dma_val[3];   // PA4 (ADC1_IN4)
        cam4 = adc_dma_val[4];   // PA5 (ADC1_IN5)
        cam5 = adc_dma_val[5];   // PA6 (ADC1_IN6)
        cam6 = adc_dma_val[6];   // PA7 (ADC1_IN7)
    }
}
void read_line_sensor() {
    sensor_val[0] = cam0;
    sensor_val[1] = cam1;
    sensor_val[2] = cam2;
    sensor_val[3] = cam3;
    sensor_val[4] = cam4;
    sensor_val[5] = cam5;
    sensor_val[6] = cam6;
}
void normalize_sensor()
{
    // LẤY GIÁ TRỊ ADC THỰC VÀO cam_raw
    cam_raw[0] = cam0;
    cam_raw[1] = cam1;
    cam_raw[2] = cam2;
    cam_raw[3] = cam3;
    cam_raw[4] = cam4;
    cam_raw[5] = cam5;
    cam_raw[6] = cam6;

    for(int i = 0; i < 7; i++)
    {
        int32_t val = cam_raw[i];

        if(val < cam_min[i]) val = cam_min[i];
        if(val > cam_max[i]) val = cam_max[i];

        cam_norm[i] = (val - cam_min[i]) * 1000 / (cam_max[i] - cam_min[i]);
    }
}
void reset_speed_measurement()
{
    last_encL = read_encoder_left();
    last_encR = read_encoder_right();
    integralL_speed = 0;
    integralR_speed = 0;
    last_errorL_speed = 0;
    last_errorR_speed = 0;
}
void reset_pid_line()
{
    // PID line
    integral = 0;
    last_error = 0;
}
void reset_pid_speed()
{
	    // PID speed left
    integralL_speed = 0;
    last_errorL_speed = 0;

    // PID speed right
    integralR_speed = 0;
    last_errorR_speed = 0;
}
int16_t get_line_position()
{
    volatile int32_t sum_val = 0;
    int32_t sum_weight = 0;

    // vị trí: -300, -200, -100, 0, +100, +200, +300
    int16_t weight[7] = {-1500, -1000, -500, 0, 500, 1000,1500};
		//int16_t weight[7] = {-51, -34, -17, 0, 17, 34, 51};
    for(int i=0;i<7;i++)
    {
        sum_val += cam_norm[i] * weight[i];

        sum_weight += cam_norm[i];
    }

    if(sum_weight == 0)
        return 0; // không thấy line → giữ hướng cũ

    return (sum_val / sum_weight);
}

float get_speed_rpm() //left
{
    volatile int32_t now = read_encoder_left();
    // Tính delta so với lần đọc trước
    int32_t delta = now - last_encL;
    last_encL = now;

    // Xử lý tràn số (do counter 16-bit)
    if(delta > 32767) delta -= 65536;
    if(delta < -32768) delta += 65536;
		//last_encL = now;
    // Tính RPM
    float rpm = (float)delta / encoder_cpl;  // không cần dấu trừ vì phần cứng bạn đã đấu ngược
    rpm *= (60.0 / sample_time);             // vì sample_time = 0.1s → nhân 600

    return rpm;
}
float get_speed_rpm_right()
{
    volatile int32_t now = read_encoder_right(); // TIM2
    int32_t delta = now - last_encR;
    last_encR = now;

    // xử lý tràn counter 16-bit
    if(delta > 32767) delta -= 65536;
    if(delta < -32768) delta += 65536;

    float rpm = (float)delta / encoder_cpl * (60.0 / sample_time);
    return rpm;
}
int16_t pid_speed_control_left(float target, float actual, float *integral, float *last_error)
{
		if (target < 5) {
    *integral = 0;
    *last_error = 0;
		}
    float error = target - actual;
    *integral += error*0.1;
    float derivative = (error - *last_error)/0.1;

    float output = Kp_speed_left * error + Ki_speed_left * (*integral) + Kd_speed_left * derivative;

    *last_error = error;

    // Giới hạn PWM
    if(output > 999) output = 999;
    if(output < 0)   output = 0;

    return (int16_t)output;
}
int16_t pid_speed_control_right(float target, float actual, float *integral, float *last_error)
{
		if (target < 5) {
    *integral = 0;
    *last_error = 0;
		}
    float error = target - actual;
    *integral += error * dt_speed;
    float derivative = (error - *last_error)/dt_speed;

    float output = Kp_speed_right * error + Ki_speed_right * (*integral) + Kd_speed_right * derivative;

    *last_error = error;

    // Giới hạn PWM
    if(output > 999) output = 999;
    if(output < 0)   output = 0;
		
		if (*integral > 50) *integral = 50;
		if (*integral < -50) *integral = -50;

    return (int16_t)output;
}
int16_t pid_line_output()
{
    normalize_sensor();

    error_line = get_line_position(); 

    integral += error_line * dt_position;
    float derivative_line = (error_line - last_error)/dt_position;

    float correction = Kp * error_line + Ki * integral + Kd * derivative_line;

    last_error = error_line;

    return (int16_t)correction;
}
void pid_speed_update()
{
    float actualSpeedL = get_speed_rpm();
    float actualSpeedR = get_speed_rpm_right();
		docL = actualSpeedL;
		docR = actualSpeedR;
		doc_XE = (docL+docR)/2;
     pwmL = pid_speed_control_left(targetSpeedL, actualSpeedL,
                                  &integralL_speed, &last_errorL_speed);

     pwmR = pid_speed_control_right(targetSpeedR, actualSpeedR,
                                   &integralR_speed, &last_errorR_speed); 


}
void apply_motor_output(int16_t correction)
{

    int16_t left_out  = pwmL + correction;
    int16_t right_out = pwmR - correction;
    if (left_out > 999) left_out = 999;
    if (left_out < 0)   left_out = 0;

    if (right_out > 999) right_out = 999;
    if (right_out < 0)   right_out = 0;

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, left_out);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, right_out);
}
//phien ban 1
/*void line_speed_pid_control()
{
    normalize_sensor();


    // --- PID line follower ---
    error_line = get_line_position() ; // -300 → +300

    integral += error_line;
    float derivative_line = error_line - last_error;
    float correction = Kp * error_line + Ki * integral + Kd * derivative_line;
    last_error = error_line;


    // --- Đọc tốc độ thực tế từ encoder ---
    float actualSpeedL = get_speed_rpm();         
    float actualSpeedR = get_speed_rpm_right();   

    // --- PID tốc độ ---
    int16_t pwmL = pid_speed_control_left(targetSpeedL, actualSpeedL, &integralL_speed, &last_errorL_speed);
		int16_t pwmR = pid_speed_control_right(targetSpeedR, actualSpeedR, &integralR_speed, &last_errorR_speed);
			//int16_t pwmR = targetSpeedR;
			//int16_t pwmL = targetSpeedL;
    // --- Thêm correction từ line PID --- 
    pwmL += correction;
    pwmR -= correction;
    
    // --- Set PWM ---
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwmL);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwmR);
	
}*/

void line_state_machine_step(void)
{
    // Nếu cần dùng encoder hoặc sensor để quyết định trạng thái
    // thì đọc ở đây (tuỳ bạn):
    // encR = read_encoder_right();
    // encL = read_encoder_left();
     //normalize_sensor();  // nếu muốn xem trực tiếp cam_raw / cam_norm

    switch(line_state)
    {
    case LS_LINE_FOLLOW:
        // 1. Dò line bình thường
        //line_speed_pid_control();
		//line_speed_pid_control();
		apply_motor_output(correction_line);

        // 2. Kiểm tra điều kiện chuyển trạng thái
        //    Ví dụ: gặp vị trí dừng nhận hàng (3 cảm biến giữa thấy line, đi đủ xung...)
        //    TODO: Bạn tự điền điều kiện của mình:
        /*
        if (điều_kiện_dừng_nhận_hàng)
        {
            line_state = LS_STOP_WAIT_WEIGHT;
            stop_dongco();
            state_start_time = HAL_GetTick();
            encR_at_state_start = read_encoder_right();
            encL_at_state_start = read_encoder_left();
        }
				

        // Ví dụ: gặp ngã rẽ trái
        if (điều_kiện_gặp_ngã_rẽ_trái)
        {
            line_state = LS_TURN_LEFT;
            state_start_time = HAL_GetTick();
            encR_at_state_start = read_encoder_right();
            encL_at_state_start = read_encoder_left();
        }
        */
				//Dieu kien nhan hang
								 if (cam_raw[2] > 1000 && cam_raw[3] > 1000 && cam_raw[4] > 1000 /*&& cam_raw[3] > 1000*/
									/*&& encR > 12500 && encR < 14000*/ && force_left == 1 && force_right == 0)
				{
					line_state = LS_TURN_LEFT;
					
				}
								 else if ( cam_raw[2] > 1000 && cam_raw[3] > 1000 && cam_raw[4] > 1000 && force_right == 1 && force_left == 0)
				{
					line_state = LS_TURN_RIGHT;
				}
				else if(encR > 8500 && decrease_1 == 1)
				{ 
					targetSpeedL = 35;
					targetSpeedR = 35;
					decrease_1 = 0;
				}
				else if( force_left == 1 && encR > 13500 && decrease_2 == 1)
				{
					targetSpeedL = 100;
					targetSpeedR = 100;
					//reset_all_pid();
					//reset_pid_line();
					//reset_pid_speed();
					//reset_speed_measurement();
					decrease_2 = 0;
				}
				else if (force_right == 1 && encR > 13500 && decrease_2 == 1)
				{
					targetSpeedL = 100;
					targetSpeedR = 100;
					//reset_all_pid();
					decrease_2 = 0;
				}
					
				else if((force_right == 1 || force_left == 1) && encR > 25000 && decrease_3 == 1)
				{
					targetSpeedL = 35;
					targetSpeedR = 35;
					decrease_3 = 0;
				}
				
				else if(cam_raw[2] > 1000 && cam_raw[3] > 1000 && cam_raw[4] > 1000 && !load_stop_done )
				{
					stop_dongco();
					line_state = LS_STOP_WAIT_WEIGHT;
					load_stop_done = 1;  // đánh dấu là đã dừng
					__HAL_TIM_SET_COUNTER(&htim2, 0);
					__HAL_TIM_SET_COUNTER(&htim4, 0);
					encR = 0;

				}
				 else if (cam_raw[2] < 300 && cam_raw[4] < 300  && cam_raw[5] < 300 && cam_raw[6] < 300 && cam_raw[1] < 300 && cam_raw[0] < 300&& stop == 1 && cam_raw[3] < 300)
				{
							line_state = LS_STOP_WAIT_SIGNAL;
							stop_dongco();
					
				}
        break;

case LS_TURN_LEFT:
{
    static uint32_t turn_start_time = 0;

    if (turn_start_time == 0)
    {
        turn_start_time = HAL_GetTick();
    }

    // Ép rẽ trái
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 500); // phải
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 130);  // trái

    // Giữ rẽ 300 ms
    if (HAL_GetTick() - turn_start_time < 500)
    {
        break;
    }

    // ----- KẾT THÚC RẼ -----
    turn_start_time = 0;

    // Đẩy nhẹ PWM để "bắt bánh" (giữ trong vài chu kỳ)

		//HAL_Delay(50);
     //Reset PID line
    last_error = 0;
    integral   = 0;
		//reset_pid_speed();
		stop = 1;

    line_state = LS_LINE_FOLLOW;

    break;
}


case LS_TURN_RIGHT:
{
    static uint32_t turn_start_time = 0;

    // --- mới vào state ---
    if (turn_start_time == 0)
    {
        turn_start_time = HAL_GetTick();
    }

    // --- ÉP RẼ PHẢI ---
    // Trái nhanh, phải chậm
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 130);   // phải
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 500);  // trái
    // --- giữ rẽ 300 ms ---
    if (HAL_GetTick() - turn_start_time < 500)
    {
        break;
    }

    // ----- KẾT THÚC RẼ -----
    turn_start_time = 0;

    // Cho xe "ăn ga" nhẹ để không khựng
    //pwmL = 500;
    //pwmR = 500;

    // Reset PID line để vào thẳng mượt
    last_error = 0;
    integral   = 0;

		stop = 1;

    line_state = LS_LINE_FOLLOW;

    break;
}


    case LS_STOP_WAIT_WEIGHT:
        // 1. Dừng hẳn
        stop_dongco();
					HAL_GPIO_WritePin(GPIOB,GPIO_PIN_4,1);
					HAL_GPIO_WritePin(GPIOB,GPIO_PIN_5,0);
					HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,1);
					HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,0);
					
				// --- BƯỚC 1: CHƯA PHÁT HIỆN VẬT ---
    if (object_detect == 0)
    {
        // Khi nào weight > 50 mới coi là có vật đặt lên
        if (weight > 50.0f)
        {
            object_detect = 1;
            detect_time   = HAL_GetTick();   // bắt đầu đếm 1 giây TỪ LÚC CÓ VẬT
        }
        break;  // chưa có vật → đứng im, đợi tiếp
    }

    // --- BƯỚC 2: ĐÃ PHÁT HIỆN VẬT → CHỜ ĐỦ 1 GIÂY ---
    if (HAL_GetTick() - detect_time < 1000)
    {
        // chưa đủ 1s, tiếp tục đứng yên, vòng while(1) vẫn chạy,
        // nên weight vẫn tiếp tục được cập nhật mỗi 50ms
        break;
    }

    // --- BƯỚC 3: ĐỦ 1 GIÂY → LẤY 1 GIÁ TRỊ WEIGHT DUY NHẤT ---
    float w = weight;    // lúc này đã "leo lên" gần giá trị cuối cùng của vật

    if (w > 800 && w < 1200)
    {
        //reset_all_pid();
				reset_pid_line();
				reset_pid_speed();
				// Đặt lại tốc độ để xe chạy như ban đầu
				targetSpeedL = 100;
				targetSpeedR = 100;
				// Reset bộ đo tốc độ — TRÁNH GIẬT/VỌT
				reset_speed_measurement();

        force_left   = 1;
        force_right  = 0;
				HAL_Delay(500);
				chay_thang();
				HAL_Delay(300);
        line_state   = LS_LINE_FOLLOW;

        // chuẩn bị cho lần cân sau
        object_detect = 0;
			    vIntL = vIntR = 0;
				vLastErrL = vLastErrR = 0;

    }
    else if (w > 1700 && w < 2500)
    {
        reset_pid_line();
				reset_pid_speed();

				// Đặt lại tốc độ để xe chạy như ban đầu
				targetSpeedL = 100;
				targetSpeedR = 100;
				// Reset bộ đo tốc độ — TRÁNH GIẬT/VỌT
				reset_speed_measurement();
			
        force_left   = 0;
        force_right  = 1;
				HAL_Delay(500);
				chay_thang();
				HAL_Delay(300);
        line_state   = LS_LINE_FOLLOW;

        object_detect = 0;
			    vIntL = vIntR = 0;
    vLastErrL = vLastErrR = 0;

    }
    else
    {
        // Trường hợp cân "lạ" (quá nhẹ, quá nặng, đặt lệch...)
        // tuỳ bạn muốn xử lý sao:
        // - bật LED báo lỗi
        // - hoặc cho phép đặt lại: object_detect = 0;
    }
        break;
    

    case LS_STOP_WAIT_SIGNAL:
        // 1. Dừng
        stop_dongco();
				integral   = 0;
        last_error = 0;
        break;

    }
		
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_ADC1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
// BẮT ĐẦU ĐỌC ADC BẰNG DMA
HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma_val, 7);
//Loadcell
    HX711_Offset = -207000;
     HX711_Scale = 409.37f;
	chieu_thuan_dongco_trai();
	chieu_thuan_dongco_phai();

targetSpeed_rpm = (targetSpeed_ms * 60.0f) / WHEEL_CIRC;
 //chay_thang();
//HAL_Delay(7000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		encR = read_encoder_right();
		encL = read_encoder_left();
    uint32_t now = HAL_GetTick();
		
    // --- Đọc loadcell 50ms ---
		if(line_state == LS_STOP_WAIT_WEIGHT)
		{
    static uint32_t last_hx = 0;
    if(now - last_hx >= 50)
    {
        weight = HX711_ReadWeight();
        last_hx = now;
    }
		}
		if(line_state == LS_LINE_FOLLOW)
		{
			static uint32_t uart = 0;
			if(now - uart >= 100)
			{
				float speed_ms;	
				speed_ms = doc_XE * 3.1415926f * 0.08f / 60.0f;
				sprintf(tx_buffer, "%.1f m/s\n", speed_ms);
        uart = now;
								HAL_UART_Transmit(&huart3,
                         (uint8_t*)tx_buffer,
                         strlen(tx_buffer), 100);
		}
	}
    // --- PID line (10ms) ---
		if(line_state == LS_LINE_FOLLOW)
		{
    static uint32_t last_line = 0;
    if(now - last_line >= 10)
    {
        last_line = now;
        correction_line = pid_line_output();
    }
		}

    // --- PID speed (10ms) ---
		if(line_state == LS_LINE_FOLLOW)
		{
    static uint32_t last_speed = 0;
    if(now - last_speed >= 100)
    {
        last_speed = now;
        pid_speed_update();
    }
	}


		line_state_machine_step();
		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 7;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 79;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 2;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 2;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 2;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 2;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|AIN1_Pin|AIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB0 AIN1_Pin AIN2_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_0|AIN1_Pin|AIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA10 PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
