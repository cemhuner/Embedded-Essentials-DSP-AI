
#include "main.h"
#include <stdio.h>
#include "arm_math.h"

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;

#define FFT_SIZE 128
#define SAMPLE_RATE 16000
#define FREQUENCY 5000

arm_rfft_fast_instance_f32 rfft_instance;

// Buffers
float32_t input_buffer[FFT_SIZE];
float32_t output_buffer[FFT_SIZE];
float32_t magnitude_buffer[FFT_SIZE/2];

static void enable_fpu(void);

int main(void)
{

	arm_rfft_fast_init_f32(&rfft_instance, FFT_SIZE);
	enable_fpu();
    // Generate input signal
    for(int i = 0; i < FFT_SIZE; i++)
    {
        input_buffer[i] = arm_sin_f32(2*PI*FREQUENCY*i / SAMPLE_RATE);

    }
    arm_rfft_fast_f32(&rfft_instance, input_buffer, output_buffer,0);
    arm_cmplx_mag_f32(output_buffer, magnitude_buffer, FFT_SIZE/2);
    for(int i = 0; i<FFT_SIZE; i++)
        {
        	printf("frequency %.1f: %.2f\r\n", (float32_t)(i*SAMPLE_RATE)/FFT_SIZE, magnitude_buffer[i]);

        }

}

static void enable_fpu(void)
{
    /*Enable Floating Point Unit : Enable CP10 and CP11 full access*/
    SCB->CPACR |= (0xF << 20);
}



