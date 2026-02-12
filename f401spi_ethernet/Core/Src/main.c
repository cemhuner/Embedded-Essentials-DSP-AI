#include "main.h"
#include <stdio.h>
#include <string.h>
#include "wizchip_conf.h"
#include "socket.h"
#include "arm_math.h" // DSP Kütüphanesi şarttır

// --- AYARLAR ---
#define FFT_SIZE 128
#define SAMPLE_RATE 16000
#define FREQUENCY 5000     // Test sinyali frekansı
#define SEND_COUNT (FFT_SIZE / 2) // Simetrik olduğu için yarısını yolluyoruz (64 eleman)
#define TOTAL_BYTES (SEND_COUNT * sizeof(float32_t)) // 64 * 4 = 256 Byte

// --- AĞ AYARLARI ---
wiz_NetInfo gWIZNETINFO = { .mac = {0x00, 0x08, 0xdc, 0xab, 0xcd, 0xef},
                            .ip = {192, 168, 1, 100},
                            .sn = {255, 255, 255, 0},
                            .gw = {192, 168, 1, 1},
                            .dns = {8, 8, 8, 8},
                            .dhcp = NETINFO_STATIC };

// Hedef Bilgisayarın IP'si (Kendi bilgisayarınızın IP'si ile değiştirin!)
uint8_t dest_ip[4] = {192, 168, 1, 101};
uint16_t dest_port = 5000;

// --- GLOBAL DEĞİŞKENLER (Stack taşmasını önlemek için) ---
uint8_t rx_tx_buff_sizes[] = {2, 2, 2, 2, 2, 2, 2, 2};
uint8_t data_buf[2048]; // Ethernet buffer

// FFT Değişkenleri
arm_rfft_fast_instance_f32 rfft_instance;
float32_t input_buffer[FFT_SIZE];
float32_t output_buffer[FFT_SIZE];
float32_t magnitude_buffer[SEND_COUNT];

SPI_HandleTypeDef hspi1;

DMA_HandleTypeDef hdma_spi1_rx;

DMA_HandleTypeDef hdma_spi1_tx;

// Fonksiyon Prototipleri
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
void W5500_Init_Hardware(void);
int32_t tcp_client_fft_raw(uint8_t sn, uint8_t* buf, uint16_t port);

// W5500 Callbackleri
void W5500_Select(void);
void W5500_Unselect(void);
void W5500_ReadBuff(uint8_t* buff, uint16_t len);
void W5500_WriteBuff(uint8_t* buff, uint16_t len);
uint8_t W5500_ReadByte(void);
void W5500_WriteByte(uint8_t byte);

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();

  // W5500 Hazırlık
  W5500_Init_Hardware();

  while (1)
  {
      // Socket 0 üzerinden Client modunda çalış
      tcp_client_fft_raw(0, data_buf, 5000);
  }
}

// --- FFT HESAPLAYIP RAW GÖNDEREN FONKSİYON ---
int32_t tcp_client_fft_raw(uint8_t sn, uint8_t* buf, uint16_t port)
{
   int32_t ret;
   static uint8_t fft_initialized = 0;

   // 1. FFT Init (Sadece ilk girişte)
   if(fft_initialized == 0) {
       arm_rfft_fast_init_f32(&rfft_instance, FFT_SIZE);
       fft_initialized = 1;
   }

   switch(getSn_SR(sn))
   {
      case SOCK_ESTABLISHED :
         if(getSn_IR(sn) & Sn_IR_CON) {
            setSn_IR(sn, Sn_IR_CON);
         }

         // 2. Sinyal Oluştur (Simülasyon)
         for(int i = 0; i < FFT_SIZE; i++) {
             // 5kHz sinyal
             input_buffer[i] = arm_sin_f32(2*PI*FREQUENCY*i / SAMPLE_RATE);
         }

         // 3. FFT Hesapla
         arm_rfft_fast_f32(&rfft_instance, input_buffer, output_buffer, 0);
         arm_cmplx_mag_f32(output_buffer, magnitude_buffer, SEND_COUNT);

         // 4. HAM VERİYİ GÖNDER (String çevrimi yok!)
         // magnitude_buffer bellekte zaten float (byte) dizisi olarak duruyor.
         // Doğrudan pointer vererek yolluyoruz.
         ret = send(sn, (uint8_t*)magnitude_buffer, TOTAL_BYTES);

         if(ret < 0) {
            close(sn);
            return ret;
         }

         // PC'nin çizim hızına yetişmesi için ufak bir bekleme
         HAL_Delay(50);
         break;

      case SOCK_CLOSE_WAIT :
         close(sn); // Bağlantı koparsa kapat
         break;

      case SOCK_CLOSED:
         socket(sn, Sn_MR_TCP, port, 0x00); // Kapalıysa soketi oluştur
         break;

      case SOCK_INIT :
         // Hedef PC'ye bağlan
         ret = connect(sn, dest_ip, dest_port);
         if(ret < 0 || ret == SOCKERR_TIMEOUT) {
             close(sn); // Bağlanamazsa kapat, tekrar dener
         }
         break;

      default:
         break;
   }
   return 1;
}

// --- STANDART INIT VE CALLBACK FONKSİYONLARI ---
void W5500_Init_Hardware(void) {
    HAL_GPIO_WritePin(GPIOA, RESET_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(GPIOA, RESET_Pin, GPIO_PIN_SET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(GPIOA, CS_Pin, GPIO_PIN_SET);

    reg_wizchip_cs_cbfunc(W5500_Select, W5500_Unselect);
    reg_wizchip_spi_cbfunc(W5500_ReadByte, W5500_WriteByte);
    reg_wizchip_spiburst_cbfunc(W5500_ReadBuff, W5500_WriteBuff);

    wizchip_init(rx_tx_buff_sizes, rx_tx_buff_sizes);
    ctlnetwork(CN_SET_NETINFO, (void*)&gWIZNETINFO);
}

void W5500_Select(void) { HAL_GPIO_WritePin(GPIOA, CS_Pin, GPIO_PIN_RESET); }
void W5500_Unselect(void) { HAL_GPIO_WritePin(GPIOA, CS_Pin, GPIO_PIN_SET); }
void W5500_WriteByte(uint8_t byte) { HAL_SPI_Transmit(&hspi1, &byte, 1, HAL_MAX_DELAY); }
uint8_t W5500_ReadByte(void) { uint8_t rb; HAL_SPI_Receive(&hspi1, &rb, 1, HAL_MAX_DELAY); return rb; }
void W5500_WriteBuff(uint8_t* buff, uint16_t len) { HAL_SPI_Transmit(&hspi1, buff, len, HAL_MAX_DELAY); }
void W5500_ReadBuff(uint8_t* buff, uint16_t len) { HAL_SPI_Receive(&hspi1, buff, len, HAL_MAX_DELAY); }

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}

static void MX_SPI1_Init(void) {
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  HAL_SPI_Init(&hspi1);
}

static void MX_DMA_Init(void) {
  __HAL_RCC_DMA2_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, RESET_Pin|CS_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = RESET_Pin|CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
