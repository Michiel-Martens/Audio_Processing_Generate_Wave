/******************************************************************************
* File Name:   main.c
*
* Description: This is the source code for the I2S Audio example
*              for ModusToolbox. Modified to generate and play different
*              waveforms: sine, square, and sawtooth.
*
* Related Document: See README.md
*
*******************************************************************************
* Copyright 2019-2023, Cypress Semiconductor Corporation (an Infineon company) or
* an affiliate of Cypress Semiconductor Corporation.  All rights reserved.
*
* This software, including source code, documentation and related
* materials ("Software") is owned by Cypress Semiconductor Corporation
* or one of its affiliates ("Cypress") and is protected by and subject to
* worldwide patent protection (United States and foreign),
* United States copyright laws and international treaty provisions.
* Therefore, you may use this Software only as provided in the license
* agreement accompanying the software package from which you
* obtained this Software ("EULA").
* If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
* non-transferable license to copy, modify, and compile the Software
* source code solely for use in connection with Cypress's
* integrated circuit products.  Any reproduction, modification, translation,
* compilation, or representation of this Software except as specified
* above is prohibited without the express written permission of Cypress.
*
* Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
* EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
* WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
* reserves the right to make changes to the Software without notice. Cypress
* does not assume any liability arising out of the application or use of the
* Software or any product or circuit described in the Software. Cypress does
* not authorize its products for use in any products where a malfunction or
* failure of the Cypress product may reasonably be expected to result in
* significant property damage, injury or death ("High Risk Product"). By
* including Cypress's product in a High Risk Product, the manufacturer
* of such system or application assumes all risk of such use and in doing
* so agrees to indemnify Cypress against all liability.
*******************************************************************************/

#include "cyhal.h"
#include "cybsp.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifdef USE_AK4954A
    #include "mtb_ak4954a.h"
#endif

/*******************************************************************************
* Macros
********************************************************************************/
/* Master I2C Settings */
#define MI2C_TIMEOUT_MS     10u         /* in ms */
/* Note that we are not able to achieve the desired frequency, so we round up
*  the frequency values to avoid mismatches */
/* Master Clock (MCLK) Settings */
#define MCLK_FREQ_HZ        4083000u    /* in Hz (Ideally 4.096 MHz) */
#define MCLK_DUTY_CYCLE     50.0f       /* in %  */
/* Clock Settings */
#define AUDIO_SYS_CLOCK_HZ  98000000u   /* in Hz (Ideally 98.304 MHz) */
/* PWM MCLK Pin */
#define MCLK_PIN            P5_0
/* Debounce delay for the button */
#define DEBOUNCE_DELAY_MS   10u         /* in ms */
/* HFCLK1 Clock Divider */
#define HFCLK1_CLK_DIVIDER  4u

/* Waveform generation parameters */
#define SAMPLE_RATE         16000       /* Must match i2s_config.sample_rate_hz */
#define BASE_FREQUENCY      440         /* Frequency of the waveform in Hz (A4 note) */
#define AMPLITUDE           30000       /* Amplitude (max 32767 for 16-bit audio) */
#define BUFFER_SIZE         51200         /* Number of samples in the buffer */

/* Waveform selection - change this to select different waveform */
#define WAVEFORM_SINE       0
#define WAVEFORM_SQUARE     1
#define WAVEFORM_SAWTOOTH   2

/* Select which waveform to play */
#define SELECTED_WAVEFORM   WAVEFORM_SAWTOOTH  /* Change this to WAVEFORM_SQUARE or WAVEFORM_SAWTOOTH */

/*******************************************************************************
* Function Prototypes
********************************************************************************/
void i2s_isr_handler(void *arg, cyhal_i2s_event_t event);
void clock_init(void);
void generate_sine_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude);
void generate_square_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude);
void generate_sawtooth_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude);
void generate_waveform(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude, uint8_t waveform_type);

/*******************************************************************************
* Global Variables
********************************************************************************/
/* HAL Objects */
cyhal_pwm_t mclk_pwm;
#ifdef USE_AK4954A
cyhal_i2c_t mi2c;
#endif
cyhal_i2s_t i2s;
cyhal_clock_t audio_clock;
cyhal_clock_t pll_clock;
cyhal_clock_t fll_clock;
cyhal_clock_t system_clock;

/* Audio buffer */
int16_t audio_buffer[BUFFER_SIZE];

/* HAL Configs */
#ifdef USE_AK4954A
const cyhal_i2c_cfg_t mi2c_config = {
    .is_slave        = false,
    .address         = 0,
    .frequencyhal_hz = 400000
};
#endif
const cyhal_i2s_pins_t i2s_pins = {
    .sck  = P5_1,
    .ws   = P5_2,
    .data = P5_3,
    .mclk = NC,
};
const cyhal_i2s_config_t i2s_config = {
    .is_tx_slave    = false,    /* TX is Master */
    .is_rx_slave    = false,    /* RX not used */
    .mclk_hz        = 0,        /* External MCLK not used */
    .channel_length = 32,       /* In bits */
    .word_length    = 16,       /* In bits */
    .sample_rate_hz = SAMPLE_RATE,    /* In Hz */
};

/*******************************************************************************
* Function Name: generate_sine_wave
********************************************************************************
* Summary:
*  Generates a sine wave in the provided buffer.
*
* Parameters:
*  buffer: Pointer to the output buffer
*  size: Number of samples to generate
*  sample_rate: Audio sample rate in Hz
*  frequency: Desired sine wave frequency in Hz
*  amplitude: Amplitude of the sine wave (max 32767)
*
*******************************************************************************/
void generate_sine_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude)
{
    for (uint32_t i = 0; i < size; i++)
    {
        /* Calculate the phase increment per sample */
        float phase = 2.0f * M_PI * frequency * i / sample_rate;
        
        /* Generate sine wave and scale to 16-bit signed integer */
        buffer[i] = (int16_t)(amplitude * sinf(phase));
    }
}

/*******************************************************************************
* Function Name: generate_square_wave
********************************************************************************
* Summary:
*  Generates a square wave in the provided buffer.
*  A square wave alternates between +amplitude and -amplitude.
*
* Parameters:
*  buffer: Pointer to the output buffer
*  size: Number of samples to generate
*  sample_rate: Audio sample rate in Hz
*  frequency: Desired square wave frequency in Hz
*  amplitude: Amplitude of the square wave (max 32767)
*
*******************************************************************************/
void generate_square_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude)
{
    /* Calculate the number of samples per half period */
    uint32_t samples_per_period = sample_rate / frequency;
    uint32_t samples_per_half = samples_per_period / 2;
    
    for (uint32_t i = 0; i < size; i++)
    {
        /* Determine if we're in the first or second half of the period */
        if ((i % samples_per_period) < samples_per_half)
        {
            buffer[i] = (int16_t)(amplitude);      /* Positive half */
        }
        else
        {
            buffer[i] = (int16_t)(-amplitude);     /* Negative half */
        }
    }
}

/*******************************************************************************
* Function Name: generate_sawtooth_wave
********************************************************************************
* Summary:
*  Generates a sawtooth wave in the provided buffer.
*  A sawtooth wave linearly increases from -amplitude to +amplitude.
*
* Parameters:
*  buffer: Pointer to the output buffer
*  size: Number of samples to generate
*  sample_rate: Audio sample rate in Hz
*  frequency: Desired sawtooth wave frequency in Hz
*  amplitude: Amplitude of the sawtooth wave (max 32767)
*
*******************************************************************************/
void generate_sawtooth_wave(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude)
{
    /* Calculate the number of samples per period */
    uint32_t samples_per_period = sample_rate / frequency;
    
    for (uint32_t i = 0; i < size; i++)
    {
        /* Calculate position within the current period (0 to samples_per_period-1) */
        uint32_t position = i % samples_per_period;
        
        /* Calculate value: linear ramp from -amplitude to +amplitude */
        /* Map position (0 to samples_per_period-1) to amplitude (-amplitude to +amplitude) */
        float value = (2.0f * amplitude * position / samples_per_period) - amplitude;
        
        buffer[i] = (int16_t)value;
    }
}

/*******************************************************************************
* Function Name: generate_waveform
********************************************************************************
* Summary:
*  Generates a waveform based on the selected type.
*
* Parameters:
*  buffer: Pointer to the output buffer
*  size: Number of samples to generate
*  sample_rate: Audio sample rate in Hz
*  frequency: Desired waveform frequency in Hz
*  amplitude: Amplitude of the waveform (max 32767)
*  waveform_type: Type of waveform to generate
*                 (WAVEFORM_SINE, WAVEFORM_SQUARE, WAVEFORM_SAWTOOTH)
*
*******************************************************************************/
void generate_waveform(int16_t *buffer, uint32_t size, uint32_t sample_rate, uint32_t frequency, uint32_t amplitude, uint8_t waveform_type)
{
    switch(waveform_type)
    {
        case WAVEFORM_SINE:
            generate_sine_wave(buffer, size, sample_rate, frequency, amplitude);
            break;
            
        case WAVEFORM_SQUARE:
            generate_square_wave(buffer, size, sample_rate, frequency, amplitude);
            break;
            
        case WAVEFORM_SAWTOOTH:
            generate_sawtooth_wave(buffer, size, sample_rate, frequency, amplitude);
            break;
            
        default:
            /* Default to sine wave if unknown type */
            generate_sine_wave(buffer, size, sample_rate, frequency, amplitude);
            break;
    }
}

/*******************************************************************************
* Function Name: main
********************************************************************************
* Summary:
*  The main function for the Cortex-M4 CPU does the following:
*   Initialization:
*   - Initializes all the hardware blocks
*   - Generates the selected waveform audio buffer
*   Do forever loop:
*   - Enters Sleep Mode.
*   - Check if the User Button was pressed. If yes, plays the waveform.
*
* Parameters:
*  void
*
* Return:
*  int
*
*******************************************************************************/
int main(void)
{
    cy_rslt_t result;

    /* Initialize the device and board peripherals */
    result = cybsp_init() ;
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Enable global interrupts */
    __enable_irq();

    /* Init the clocks */
    clock_init();

    /* Initialize the User LED */
    cyhal_gpio_init(CYBSP_USER_LED, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, CYBSP_LED_STATE_OFF);

    /* Initialize the User Button */
    cyhal_gpio_init(CYBSP_USER_BTN, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_PULLUP, CYBSP_BTN_OFF);
    /* Enable the button interrupt to wake-up the CPU */
    cyhal_gpio_enable_event(CYBSP_USER_BTN, CYHAL_GPIO_IRQ_FALL, CYHAL_ISR_PRIORITY_DEFAULT, true);

    /* Initialize the Master Clock with a PWM */
    cyhal_pwm_init(&mclk_pwm, MCLK_PIN, NULL);
    cyhal_pwm_set_duty_cycle(&mclk_pwm, MCLK_DUTY_CYCLE, MCLK_FREQ_HZ);
    cyhal_pwm_start(&mclk_pwm);

    /* Wait for the MCLK to clock the audio codec */
    cyhal_system_delay_ms(1);

    /* Initialize the I2S */
    cyhal_i2s_init(&i2s, &i2s_pins, NULL, &i2s_config, &audio_clock);
    cyhal_i2s_register_callback(&i2s, i2s_isr_handler, NULL);
    cyhal_i2s_enable_event(&i2s, CYHAL_I2S_ASYNC_TX_COMPLETE, CYHAL_ISR_PRIORITY_DEFAULT, true);
    
    /* Generate the selected waveform audio buffer */
    generate_waveform(audio_buffer, BUFFER_SIZE, SAMPLE_RATE, BASE_FREQUENCY, AMPLITUDE, SELECTED_WAVEFORM);
    
#ifdef USE_AK4954A
    //Initialize the I2C Master

    cyhal_i2c_init(&mi2c, CYBSP_I2C_SDA, CYBSP_I2C_SCL, NULL);
    cyhal_i2c_configure(&mi2c, &mi2c_config);

    /* Configure the AK494A codec and enable it */
    result = mtb_ak4954a_init(&mi2c);
    /* If the initialization fails, reset the device */
    if (result != 0)
    {
        NVIC_SystemReset();
    }
    mtb_ak4954a_activate();
    mtb_ak4954a_adjust_volume(AK4954A_HP_VOLUME_DEFAULT);
#endif

    for(;;)
    {
        cyhal_syspm_sleep();
        /* Check if the button was pressed */
        if (cyhal_gpio_read(CYBSP_USER_BTN) == CYBSP_BTN_PRESSED)
        {
            /* Check if I2S is transmitting */
            if (cyhal_i2s_is_write_pending(&i2s))
            {
                /* If already transmitting, don't do anything */
            }
            else
            {
                /* Start the I2S TX */
                cyhal_i2s_start_tx(&i2s);

                /* If not transmitting, initiate a transfer of the waveform buffer */
                cyhal_i2s_write_async(&i2s, audio_buffer, BUFFER_SIZE);

                /* Turn ON LED to show a transmission */
                cyhal_gpio_write(CYBSP_USER_LED, CYBSP_LED_STATE_ON);
            }

            /* Debounce delay */
            cyhal_system_delay_ms(DEBOUNCE_DELAY_MS);
        }
    }
}

/*******************************************************************************
* Function Name: i2s_isr_handler
********************************************************************************
* Summary:
*  I2S ISR handler. Stop the I2S TX and turn OFF the User LED.
*
* Parameters:
*  arg: not used
*  event: event that occurred
*
*******************************************************************************/
void i2s_isr_handler(void *arg, cyhal_i2s_event_t event)
{
    (void) arg;
    (void) event;

    /* Stop the I2S TX */
    cyhal_i2s_stop_tx(&i2s);

    /* Turn off the LED */
    cyhal_gpio_write(CYBSP_USER_LED, CYBSP_LED_STATE_OFF);
}

/*******************************************************************************
* Function Name: clock_init
********************************************************************************
* Summary:
*  Initialize the clocks in the system.
*
*******************************************************************************/
void clock_init(void)
{
    /* Initialize the PLL */
    cyhal_clock_reserve(&pll_clock, &CYHAL_CLOCK_PLL[0]);
    cyhal_clock_set_frequency(&pll_clock, AUDIO_SYS_CLOCK_HZ, NULL);
    cyhal_clock_set_enabled(&pll_clock, true, true);

    /* Initialize the audio subsystem clock (HFCLK1) */
    cyhal_clock_reserve(&audio_clock, &CYHAL_CLOCK_HF[1]);
    cyhal_clock_set_source(&audio_clock, &pll_clock);

    /* Drop HFCK1 frequency for power savings */
    cyhal_clock_set_divider(&audio_clock, HFCLK1_CLK_DIVIDER);
    cyhal_clock_set_enabled(&audio_clock, true, true);

    /* Initialize the system clock (HFCLK0) */
    cyhal_clock_reserve(&system_clock, &CYHAL_CLOCK_HF[0]);
    cyhal_clock_set_source(&system_clock, &pll_clock);

    /* Disable the FLL for power savings */
    cyhal_clock_reserve(&fll_clock, &CYHAL_CLOCK_FLL);
    cyhal_clock_set_enabled(&fll_clock, false, true);
}

/* [] END OF FILE */