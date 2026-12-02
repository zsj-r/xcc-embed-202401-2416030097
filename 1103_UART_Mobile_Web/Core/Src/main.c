/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 串口进阶实验：校时 + 温湿度监测
  *                    基于 1101 USARTLCD，DHT11 采用教师提供的支持代码（PC13 边沿中断 + DWT）
  *                    对照教师实验手册：横屏LCD布局、屏蔽TIM6提交、uart统计变量
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "fsmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "lcd.h"
#include "dht11.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_QUEUE_SIZE   64u     /* 接收环形队列：接住中断收到但主循环未处理的字节 */
#define PACKET_SIZE     7u      /* 校时数据组长度 */
#define PROBE_BYTE      0xFFu   /* 0xFF探测字节：仅用于补齐接收边界，不参与校时 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 数码管（沿用例程，TIM7 动态扫描） ---- */
uint16_t *SEG_ADDR = (uint16_t *)(0x68000000);
uint8_t smgduan[10] = {0xc0,0xf9,0xa4,0xb0,0x99,0x92,0x82,0xf8,0x80,0x90};
uint8_t smgwei[6]   = {0xfe,0xfd,0xfb,0xf7,0xef,0xdf};
uint8_t ShowBuff[6];

/* ---- 软件时钟：初值取"编译时刻的电脑时间"，TIM6 每秒递增 ---- */
uint8_t year = 26, month = 11, day = 28, week = 6;
uint8_t hour = 9, minute = 41, second = 33;
const char *WeekName[7] = {"Mon","Tue","Wed","Thu","Fri","Sat","Sun"};

/* 把编译时刻(__DATE__/__TIME__, 形如 "Nov 29 2026" / "15:58:30") 写进时钟变量。
 * 这样每次"编译→下载"后，板子起步时间就是电脑时间，只差编译到下载那几分钟。 */
static void App_ClockInitFromBuild(void)
{
    const char *monTbl = "JanFebMarAprMayJunJulAugSepOctNovDec";
    int yy, mo, dd, hh, mm, ss, i;
    char mon[4];

    if (sscanf(__DATE__, "%3s %d %d", mon, &dd, &yy) == 3) {
        const char *p = strstr(monTbl, mon);
        mo = p ? (int)((p - monTbl) / 3) + 1 : 11;
        /* 由年月日算星期 1=Mon..7=Sun（基姆拉尔森公式） */
        int y = yy, m = mo;
        if (m < 3) { m += 12; y -= 1; }
        i = (dd + 2*m + 3*(m+1)/5 + y + y/4 - y/100 + y/400) % 7;
        week  = (uint8_t)(i + 1);            /* 公式 i:0=Mon..6=Sun -> week:1..7 */
        year  = (uint8_t)(yy % 100);
        month = (uint8_t)mo;
        day   = (uint8_t)dd;
    }
    if (sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss) == 3) {
        hour = (uint8_t)hh; minute = (uint8_t)mm; second = (uint8_t)ss;
    }
}

/* ---- 串口接收：回调写队列，主循环逐字节取 ---- */
uint8_t RxData = 0;
volatile uint8_t RxQueue[RX_QUEUE_SIZE];
volatile uint8_t qHead = 0, qTail = 0;

/* ---- 七字节组包与应答：pos 与 ack 完全独立 ---- */
uint8_t packet[PACKET_SIZE];
uint8_t pos = 0;         /* 组内下标 0..6，满 7 归零；由 pos 决定字段 */
uint16_t ack = 0;        /* 累计应答，0..65535 循环；文本 ACK,<n> + LF */
uint16_t EnvSeq = 0;     /* ENV 消息序号，每次有效采集递增 */
uint8_t ProbeGroup = 0;  /* 当前 7 字节组内是否出现 0xFF（探测/补齐字节） */

/* ---- 手册要求的断点调试统计变量 ---- */
volatile uint16_t uart_bytes    = 0;   /* 累计收到的字节 */
volatile uint16_t uart_frames   = 0;   /* 累计收齐的完整包（含非法包） */
volatile uint16_t uart_errors   = 0;   /* 累计非法包 */
volatile uint16_t uart_overflows= 0;   /* 队列溢出丢弃次数 */

/* ---- DHT11（教师支持代码：dht11.raw[5] = 湿度整数/小数、温度整数/小数、校验） ---- */
uint8_t temp[2] = {0}, humi[2] = {0};   /* 采集失败时保留旧数据 */
uint8_t DhtErr = 0;
uint8_t TempStr[48];
uint32_t DhtLastOkTick = 0;             /* 上次成功采集的 tick，用于检测新帧 */
uint32_t DhtLastFailures = 0;           /* 上次失败计数，用于每次失败上报一条 ERR */

/* ---- 刷新标志（中断置位，主循环消费） ---- */
volatile uint8_t TimeFresh   = 1;
volatile uint8_t DateFresh   = 1;
volatile uint8_t DhtFresh    = 1;
volatile uint8_t StatusFresh = 1;
volatile uint8_t DhtTick     = 0;
volatile uint8_t KeyPending  = 0;      /* 外部按键：中断只置位，主循环消抖 */
uint8_t  ChkStatus = 0;                /* 0=等待 1=合法 2=非法 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void DsgShowTime(void);
static void App_QueuePush(uint8_t b);
static uint8_t App_QueuePop(uint8_t *b);
static uint8_t App_IsLeap(uint8_t y);
static uint8_t App_MonthDays(uint8_t y, uint8_t m);
static uint8_t App_PacketValid(const uint8_t *p);
static void App_RxParse(void);
static void App_ClockTick(void);
static void App_LcdInitView(void);
static void App_KeyProcess(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 环形队列入队：回调（中断）中调用；队列满则丢弃并计数 */
static void App_QueuePush(uint8_t b)
{
    uint8_t next = (qHead + 1u) % RX_QUEUE_SIZE;
    if (next != qTail) { RxQueue[qHead] = b; qHead = next; }
    else uart_overflows++;
}

/* 环形队列出队：主循环中调用，返回 1 表示取到字节 */
static uint8_t App_QueuePop(uint8_t *b)
{
    if (qTail == qHead) return 0;
    *b = RxQueue[qTail];
    qTail = (qTail + 1u) % RX_QUEUE_SIZE;
    return 1;
}

/* 闰年：y 为两位年，对应 2000+y；条件 (y%4==0 && y%100!=0) || y%400==0 */
static uint8_t App_IsLeap(uint8_t y)
{
    uint16_t y4 = 2000u + y;
    return (uint8_t)(((y4 % 4u == 0u) && (y4 % 100u != 0u)) || (y4 % 400u == 0u));
}

/* 先检查月份范围，再访问天数表，杜绝越界 */
static uint8_t App_MonthDays(uint8_t y, uint8_t m)
{
    static const uint8_t md[13] = {0,31,28,31,30,31,30,31,31,30,31,30,31};
    if (m < 1u || m > 12u) return 0;
    if (m == 2u && App_IsLeap(y)) return 29;
    return md[m];
}

/* 七字节包合法性：全部通过才返回 1。星期只查 1-7，不校验与日期是否匹配 */
static uint8_t App_PacketValid(const uint8_t *p)
{
    if (p[0] > 99u)  return 0;                                   /* 年 0-99 */
    if (p[1] < 1u || p[1] > 12u) return 0;                       /* 月 1-12 */
    if (p[2] < 1u || p[2] > App_MonthDays(p[0],p[1])) return 0;  /* 日 */
    if (p[3] < 1u || p[3] > 7u) return 0;                        /* 星期 1-7 */
    if (p[4] > 23u) return 0;                                    /* 时 */
    if (p[5] > 59u || p[6] > 59u) return 0;                      /* 分、秒 */
    return 1;
}

/* 主循环：队列取字节 -> packet[pos++] -> 文本ACK -> 满7检查 -> 合法才提交
 * 文本消息：每字节 ACK,<n> + LF；7字节组结束时
 *   含 0xFF 探测字节 -> INVALID（正常边界恢复，不改时钟）
 *   合法日期包       -> 提交时间 + TIME,OK
 *   非法日期包       -> 拒绝更新 + TIME,INVALID
 * 完整包提交时短暂屏蔽 TIM6 更新中断，避免七个字段写到一半被计时打断；
 * 完成后恢复——不使用全局关中断等待 DHT11。 */
static void App_RxParse(void)
{
    uint8_t b;
    while (App_QueuePop(&b)) {
        packet[pos++] = b;
        uart_bytes++;
        if (b == PROBE_BYTE) ProbeGroup = 1;

        /* 每处理 1 字节回 1 个文本累计 ACK（替代旧二进制单字节计数） */
        ack++;
        if (ack == 0u) ack = 1u;
        printf("ACK,%u\n", (unsigned)ack);

        if (pos >= PACKET_SIZE) {
            pos = 0;                                  /* 无论合法与否都归零 */
            uart_frames++;
            if (ProbeGroup) {
                /* 0xFF 探测组：上位机用来补齐边界，属于正常步骤 */
                printf("INVALID\n");
                uart_errors++;
            } else if (App_PacketValid(packet)) {
                __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);   /* 屏蔽 TIM6 */
                year=packet[0]; month=packet[1]; day=packet[2];
                week=packet[3]; hour=packet[4];
                minute=packet[5]; second=packet[6];
                __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);    /* 恢复 TIM6 */
                DateFresh = 1; TimeFresh = 1;
                ChkStatus = 1;
                printf("TIME,OK\n");
            } else {
                uart_errors++;
                ChkStatus = 2;                        /* 非法包：保持原时钟 */
                printf("TIME,INVALID\n");
            }
            ProbeGroup = 0;
            StatusFresh = 1;
        }
    }
}

/* TIM6 每秒：时分秒递增，并置位 DHT11 采集节拍 */
static void App_ClockTick(void)
{
    if (++second >= 60) {
        second = 0;
        if (++minute >= 60) {
            minute = 0;
            if (++hour >= 24) hour = 0;
        }
    }
    TimeFresh = 1;
    DhtTick = 1;
}

/* LCD 横屏 320x240：LCD_Clear(WHITE) + LCD_Fill(下半蓝底) */
static void App_LcdInitView(void)
{
    LCD_Clear(WHITE);
    LCD_Fill(0, 120, lcddev.width, lcddev.height, BLUE); /* 终点不含：覆盖 y=120..239 */
    LCD_PrintCenter(0, 24, (u8 *)"USART Clock + DHT11 Monitor", BLUE, WHITE, 16, 0);
}

/* 按键：中断只置位标志，主循环延时消抖后动作（HAL_Delay 不放在中断里） */
static void App_KeyProcess(void)
{
    uint8_t pin;
    if (!KeyPending) return;
    pin = KeyPending;
    KeyPending = 0;
    delay_ms(15);
    if (HAL_GPIO_ReadPin(GPIOE, (uint16_t)pin) == GPIO_PIN_RESET) {
        if (pin == GPIO_PIN_0) { if (++hour   == 24) hour = 0;   TimeFresh = 1; }
        if (pin == GPIO_PIN_1) { if (++minute == 60) minute = 0; TimeFresh = 1; }
        if (pin == GPIO_PIN_2) { if (++second == 60) second = 0; TimeFresh = 1; }
    }
}

/* DHT11：教师支持代码把状态机封装在 DHT11_Task() 内，主循环只需反复调用。
 * 采集成功后 dht11.raw[0]=湿度整数 [1]=湿度小数 [2]=温度整数 [3]=温度小数 [4]=校验。
 * 成功 -> ENV,<序号>,<温度>,<湿度>,OK + LF；失败 -> ERR,DHT11,<状态> + LF，
 * 失败时保留上一次的温湿度，只把状态行标成 ERR，且不伪装成零值。 */
static void App_Dht11Fsm(void)
{
    DHT11_Task();                       /* 教师驱动内部按 2.1s 间隔自动发起采集 */
    if (dht11.successes != DhtLastOkTick) {
        DhtLastOkTick = dht11.successes;
        humi[0] = dht11.raw[0];
        humi[1] = dht11.raw[1];
        temp[0] = dht11.raw[2];
        temp[1] = dht11.raw[3];
        DhtErr  = 0u;
        DhtFresh = 1;
        if (++EnvSeq == 0u) EnvSeq = 1u;
        printf("ENV,%u,%u.%u,%u.%u,OK\n", (unsigned)EnvSeq,
               (unsigned)temp[0], (unsigned)temp[1],
               (unsigned)humi[0], (unsigned)humi[1]);
    } else if (dht11.failures != DhtLastFailures) {
        DhtLastFailures = dht11.failures;
        if (dht11.status) {
            /* 采集失败：保留旧读数，只刷新状态并上报 ERR */
            DhtErr = 1u;
            DhtFresh = 1;
            printf("ERR,DHT11,%u\n", (unsigned)dht11.status);
        }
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

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_FSMC_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  App_ClockInitFromBuild();             /* 起步时间 = 编译时刻的电脑时间 */
  LCD_Init();
  App_LcdInitView();

  DHT11_Init();
  HAL_Delay(2000);                      /* 上电等待至少 2 秒 */

  HAL_TIM_Base_Start_IT(&htim6);        /* TIM6：1 秒软件时钟 */
  HAL_TIM_Base_Start_IT(&htim7);        /* TIM7：1 ms 数码管扫描 */
  HAL_UART_Receive_IT(&huart1, &RxData, 1);
  printf("Ready. ENV/ERR/ACK/TIME over USART1 115200\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    App_RxParse();                      /* ① 串口字节处理 */
    App_KeyProcess();                   /* ② 按键主循环消抖 */
    App_Dht11Fsm();                     /* ③ DHT11 状态机推进 */

    ShowBuff[0]=hour/10;  ShowBuff[1]=hour%10;
    ShowBuff[2]=minute/10;ShowBuff[3]=minute%10;
    ShowBuff[4]=second/10;ShowBuff[5]=second%10;

    if (TimeFresh) {                    /* 时间：x=80 y=64 32像素 红字绿底 */
        sprintf((char *)TempStr, "%02d:%02d:%02d", hour, minute, second);
        LCD_ShowString(80, 64, TempStr, RED, GREEN, 32, 0);
        TimeFresh = 0;
    }
    if (DateFresh) {                    /* 日期：先清 y=100-115 整行，再居中蓝字白底 */
        LCD_Fill(0, 100, lcddev.width, 116, WHITE);
        sprintf((char *)TempStr, "20%02d-%02d-%02d %s", year, month, day, WeekName[week-1]);
        LCD_PrintCenter(0, 100, (u8 *)TempStr, BLUE, WHITE, 16, 0);
        DateFresh = 0;
    }
    if (DhtFresh) {                     /* 温湿度：x=16 y=120/144 24像素 白字蓝底 */
        if (!DhtErr) {
            sprintf((char *)TempStr, "TEMP:%d.%d C      ", temp[0], temp[1]);
            LCD_ShowString(16, 120, TempStr, WHITE, BLUE, 24, 0);
            sprintf((char *)TempStr, "HUMI:%d.%d %%RH    ", humi[0], humi[1]);
            LCD_ShowString(16, 144, TempStr, WHITE, BLUE, 24, 0);
        }
        DhtFresh = 0;
        StatusFresh = 1;
    }
    if (StatusFresh) {                  /* 状态：x=16 y=208 16像素 白字蓝底 */
        sprintf((char *)TempStr, "DHT:%s A:%3u N:%3u",
                DhtErr ? "ERR" : "OK", (unsigned)ack, (unsigned)EnvSeq);
        LCD_ShowString(16, 208, TempStr, WHITE, BLUE, 16, 0);
        StatusFresh = 0;
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration  (HSE 8MHz -> PLL 168MHz, APB1=/4)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

/* USER CODE BEGIN 4 */
void DsgShowTime(void)
{
     uint16_t i;
    *SEG_ADDR=(smgwei[0]<<8)+smgduan[hour/10];
    for(i=0;i<2000;i++);
    *SEG_ADDR=(smgwei[1]<<8)+(smgduan[hour%10]&0x7f);
    for(i=0;i<2000;i++);
    *SEG_ADDR=(smgwei[2]<<8)+smgduan[minute/10];
    for(i=0;i<2000;i++);
    *SEG_ADDR=(smgwei[3]<<8)+(smgduan[minute%10]&0x7f);
    for(i=0;i<2000;i++);
    *SEG_ADDR=(smgwei[4]<<8)+smgduan[second/10];
    for(i=0;i<2000;i++);
    *SEG_ADDR=(smgwei[5]<<8)+smgduan[second%10];
    for(i=0;i<2000;i++);
}

/* 基于 SysTick->VAL 的微秒延时：不占用硬件定时器，与 HAL_Delay 共存 */
void delay_us(uint32_t nus)
{
    uint32_t ticks, told, tnow, tcnt = 0;
    uint32_t reload = SysTick->LOAD + 1;
    ticks = nus * (SystemCoreClock / 1000000u);
    told  = SysTick->VAL;
    while (1) {
        tnow = SysTick->VAL;
        if (tnow != told) {
            if (tnow < told) tcnt += told - tnow;
            else             tcnt += reload - tnow + told;
            told = tnow;
            if (tcnt >= ticks) break;
        }
    }
}
void delay_ms(uint32_t nms)
{
    while (nms--) delay_us(1000);
}

/* 串口1接收完成回调：只入队 + 续订，解析交给主循环 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        App_QueuePush(RxData);                    /* 保存字节 */
        HAL_UART_Receive_IT(&huart1, &RxData, 1); /* 立即续订 */
    }
}

/* 外部中断回调：按键只置位标志（主循环消抖）；PC13 交给 DWT 脉宽记录 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_13) { DHT11_EdgeIRQ(); return; }
    /* 教师支持代码在 DHT11_EdgeIRQ 内自行用 DWT 记录边沿时刻 */
    if (GPIO_Pin == GPIO_PIN_0 || GPIO_Pin == GPIO_PIN_1 || GPIO_Pin == GPIO_PIN_2)
        KeyPending = GPIO_Pin;
}

/* 定时器周期回调：TIM6 走时，TIM7 每次刷新一个数码管位置 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint8_t FreshenIndex = 0;
    if (htim->Instance == TIM6) App_ClockTick();
    if (htim->Instance == TIM7) {
        if (FreshenIndex == 1 || FreshenIndex == 3)
            *SEG_ADDR = (smgwei[FreshenIndex]<<8) + (smgduan[ShowBuff[FreshenIndex]] & 0x7f);
        else
            *SEG_ADDR = (smgwei[FreshenIndex]<<8) + smgduan[ShowBuff[FreshenIndex]];
        if (++FreshenIndex == 6) FreshenIndex = 0;
    }
}

/* printf 重定向到 USART1 */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 1000);
    return ch;
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
