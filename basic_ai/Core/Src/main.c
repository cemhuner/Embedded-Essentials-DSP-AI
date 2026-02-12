/*
 * STM32F411 - BATCH PROCESSING MODE
 * AI Model: Sine Wave
 * Packet: 100 Samples per TCP Frame
 */

#include "main.h"
#include <string.h>
#include <stdio.h>
#include "wizchip_conf.h"
#include "socket.h"
#include "network.h"
#include "network_data.h"

// --- AYARLAR ---
#define SOCK_TCP_CLIENT     0
#define SERVER_PORT         6000
uint8_t serverIP[4]       = {192, 168, 1, 103}; // PC IP ADRESİNİ GÜNCELLE

// --- PROTOKOL & BATCH AYARLARI ---
#define BATCH_SIZE          100              // Tek paketteki örnek sayısı
#define PROTOCOL_HEADER     0xAA55AA55
// Header (4) + (100 * 4) = 404 Byte
#define PACKET_SIZE         (4 + (BATCH_SIZE * 4))

wiz_NetInfo netInfo = {
    .mac  = {0x00, 0x08, 0xDC, 0x11, 0x22, 0x33},
    .ip   = {192, 168, 1, 107},
    .sn   = {255, 255, 255, 0},
    .gw   = {192, 168, 1, 1},
    .dns  = {8, 8, 8, 8},
    .dhcp = NETINFO_STATIC
};

// AI Bellek Alanları
AI_ALIGNED(4) ai_u8 activations[AI_NETWORK_DATA_ACTIVATIONS_SIZE];
ai_float in_data[AI_NETWORK_IN_1_SIZE];
ai_float out_data[AI_NETWORK_OUT_1_SIZE];
ai_handle network = AI_HANDLE_NULL;

// Transfer Bufferları (Büyük Boyutlu)
uint8_t rx_buffer[PACKET_SIZE];
uint8_t tx_buffer[PACKET_SIZE];

SPI_HandleTypeDef hspi1;

// Fonksiyon Prototipleri
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
int ai_init(void);
int ai_run(float input_val, float *output_val);
void W5500_Select(void);
void W5500_Deselect(void);
void W5500_ReadBuff(uint8_t* buff, uint16_t len);
void W5500_WriteBuff(uint8_t* buff, uint16_t len);
uint8_t W5500_ReadByte(void);
void W5500_WriteByte(uint8_t b);

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI1_Init();

    // W5500 Reset
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(100);

    // W5500 Init
    reg_wizchip_cs_cbfunc(W5500_Select, W5500_Deselect);
    reg_wizchip_spi_cbfunc(W5500_ReadByte, W5500_WriteByte);
    reg_wizchip_spiburst_cbfunc(W5500_ReadBuff, W5500_WriteBuff);

    // Soket belleklerini 4KB yapalım (Büyük paketler için rahat olsun)
    uint8_t memsize[2][8] = {{4, 2, 2, 0, 0, 0, 0, 0}, {4, 2, 2, 0, 0, 0, 0, 0}};
    if (ctlwizchip(CW_INIT_WIZCHIP, (void*)memsize) == -1) while(1);
    ctlnetwork(CN_SET_NETINFO, (void*)&netInfo);

    // AI Init
    if (ai_init() != 0) while(1);

    uint8_t socket_status;
    uint32_t last_conn_try = 0;

    while (1) {
        socket_status = getSn_SR(SOCK_TCP_CLIENT);

        if (socket_status == SOCK_CLOSED) {
            socket(SOCK_TCP_CLIENT, Sn_MR_TCP, 5000, 0);
            last_conn_try = HAL_GetTick();
        }
        else if (socket_status == SOCK_INIT) {
            if ((HAL_GetTick() - last_conn_try) > 1000) {
                connect(SOCK_TCP_CLIENT, serverIP, SERVER_PORT);
                last_conn_try = HAL_GetTick();
            }
        }
        else if (socket_status == SOCK_ESTABLISHED) {

            // Veri boyutunu kontrol et (404 Byte bekliyoruz)
            if (getSn_RX_RSR(SOCK_TCP_CLIENT) >= PACKET_SIZE) {

                // 1. Veriyi Al
                recv(SOCK_TCP_CLIENT, rx_buffer, PACKET_SIZE);

                // 2. Header Kontrolü
                uint32_t header_in;
                memcpy(&header_in, rx_buffer, 4);

                if (header_in == PROTOCOL_HEADER) {

                    // Cevap paketi için Header'ı yerleştir
                    memcpy(tx_buffer, &header_in, 4);

                    // 3. BATCH PROCESS (100 Sample için Döngü)
                    float input_val, output_val;

                    for (int i = 0; i < BATCH_SIZE; i++) {
                        // Veri buffer'dan çek (Offset: 4 byte header + i * 4 byte float)
                        int offset = 4 + (i * 4);

                        memcpy(&input_val, &rx_buffer[offset], 4);

                        // Yapay Zekayı Çalıştır
                        ai_run(input_val, &output_val);

                        // Sonucu çıkış buffer'ına yaz
                        memcpy(&tx_buffer[offset], &output_val, 4);
                    }

                    // 4. Tüm Sonuçları Tek Pakette Gönder
                    send(SOCK_TCP_CLIENT, tx_buffer, PACKET_SIZE);

                    // Debug LED Toggle
                    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8);
                }
            }
        }
        else if (socket_status == SOCK_CLOSE_WAIT) {
            disconnect(SOCK_TCP_CLIENT);
        }
    }
}

// --- AI Fonksiyonları ---
int ai_init(void) {
    ai_error err;
    const ai_handle acts[] = { activations };
    err = ai_network_create_and_init(&network, acts, NULL);
    return (err.type == AI_ERROR_NONE) ? 0 : -1;
}

int ai_run(float input_val, float *output_val) {
    ai_buffer *ai_input_buf = ai_network_inputs_get(network, NULL);
    ai_buffer *ai_output_buf = ai_network_outputs_get(network, NULL);

    in_data[0] = (ai_float)input_val;

    ai_input_buf[0].data = AI_HANDLE_PTR(in_data);
    ai_output_buf[0].data = AI_HANDLE_PTR(out_data);

    if (ai_network_run(network, ai_input_buf, ai_output_buf) != 1) return -1;

    *output_val = (float)out_data[0];
    return 0;
}

// --- W5500 SPI (Blocking) ---
void W5500_Select(void) { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); }
void W5500_Deselect(void) { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); }
void W5500_ReadBuff(uint8_t* buff, uint16_t len) { HAL_SPI_Receive(&hspi1, buff, len, 1000); }
void W5500_WriteBuff(uint8_t* buff, uint16_t len) { HAL_SPI_Transmit(&hspi1, buff, len, 1000); }
uint8_t W5500_ReadByte(void) { uint8_t b; HAL_SPI_Receive(&hspi1, &b, 1, 100); return b; }
void W5500_WriteByte(uint8_t b) { HAL_SPI_Transmit(&hspi1, &b, 1, 100); }

// --- HAL Configs (Aynısı) ---
void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 100;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3);
}
static void MX_SPI1_Init(void) {
    hspi1.Instance = SPI1; hspi1.Init.Mode = SPI_MODE_MASTER; hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT; hspi1.Init.CLKPolarity = SPI_POLARITY_LOW; hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT; hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE; hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    HAL_SPI_Init(&hspi1);
}
static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_7; GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_6; HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = GPIO_PIN_8; GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW; HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
void Error_Handler(void) { __disable_irq(); while (1); }
