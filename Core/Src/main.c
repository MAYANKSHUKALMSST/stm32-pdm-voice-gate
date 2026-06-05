/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "usb_host.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

I2S_HandleTypeDef hi2s2;
I2S_HandleTypeDef hi2s3;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi3_tx;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
volatile int16_t graph_data  = 0;   // gated audio output (SWV trace 1)
volatile int16_t graph_floor = 0;   // adaptive noise floor level (SWV trace 2, diagnostic)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2S2_Init(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ======================================================================
// MP45DT02 PDM Mic  ->  Boxcar Decimation  ->  Noise Gate  ->  CS43L22 DAC  (16 kHz)
//
// I2S2: Philips, 16-bit, 32 kHz  ->  PDM bit clock = 1.024 MHz
// DMA: 64000 half-words/sec, interleaved L (mic) and R (inactive = 0).
//
// Decimation: 4 consecutive DMA words = 64 PDM bits -> 1 PCM sample @ 16 kHz.
//   Sum of 4 pops = raw (range 0-64).
//   Silence: raw ≈ 16  (2 L-words × 50% duty × 16 bits = 16 ones,  2 R-words × 0 = 0)
//   Speech:  raw deviates ±2..±8 from the silence level.
//
// DC removal: slow exponential average tracks mic bias + room-temperature drift.
//   Pre-initialized to 16*256=4096 to avoid startup transients.
//   Time constant ≈ 256 samples = 16 ms.
//   After convergence: centered = raw - dc_actual ≈ 0 at silence.
//
// Gain: 3000.  Speech deviation ±4 → out ±12000.  Fits in int16. Audible.
//
// Noise Gate: VAD-driven gate suppresses background noise when silent.
//   Energy detector: sum(|centered|) over PCM_HALF samples per chunk.
//     Silence:  sum_abs ≈  64–256  (|centered| ≈ 0.25–1.0 per sample)
//     Noise:    sum_abs ≈ 256–512  (|centered| ≈ 1.0–2.0 per sample)
//     Speech:   sum_abs ≈ 768–3072 (|centered| ≈ 3.0–12 per sample)
//   Gate gain (gate_q8) in Q8: 0=muted, 256=full pass-through.
//   Attack: fast (+GATE_ATTACK_STEP/chunk) so word-starts are not clipped.
//   Release: slow (-GATE_RELEASE_STEP/chunk) for natural tail-off.
//   Hysteresis: GATE_OPEN_THRESH > GATE_CLOSE_THRESH prevents chattering.
// ======================================================================

#define PDM_BUF_SIZE   2048
#define PCM_BUF_SIZE   4096
#define WORDS_PER_PCM  1      // 1 word × 16 bits = 16 PDM bits per PCM sample
#define PCM_HALF       1024   // mono samples per DMA-half callback

// -----------------------------------------------------------------------
// Noise Gate — Soft-Knee Expander Configuration
// -----------------------------------------------------------------------
// Architecture: continuous soft-knee expander (NOT a binary open/close gate).
//
// Instead of a hard threshold that causes oscillation, gate_q8 is derived
// from a LINEAR RAMP between two multiples of the adaptive noise floor:
//
//   energy ≤ noise_floor × GATE_SNR_CLOSE  →  gate_q8 = 0   (full mute)
//   energy ≥ noise_floor × GATE_SNR_OPEN   →  gate_q8 = 256 (full pass)
//   energy between the two                 →  gate_q8 linearly interpolated
//
// Because there is NO HARD THRESHOLD, there is no oscillation: the gate
// simply follows the energy level continuously.  Ambient noise (energy ≈
// noise_floor) always produces gate_q8 = 0, regardless of absolute level.
//
// GATE_SNR_OPEN : voice must exceed noise floor by this ratio to fully open.
//   3 → fully open when energy > 3× noise floor.
//   With typical fan/AC noise floor ≈ 400 and speech sum_abs ≈ 1200–2000,
//   this gives open_thresh ≈ 1200, reachable by normal nearby speech.
#define GATE_SNR_OPEN         2   // ↓ was 3: open when energy > 2× noise floor (easier to open)

// GATE_SNR_CLOSE : gate is completely closed at this ratio.
//   1 → fully closed only at 1× noise floor (ambient).
//   This widens the soft-knee region so partial speech isn't cut harshly.
#define GATE_SNR_CLOSE        1   // ↓ was 2: wider soft-knee, less harsh muting

// Hard minimums — calibrated to MP45DT02 with 1-word boxcar decimation at 8 kHz.
// Lowered to allow quieter speech to fully open the gate.
#define GATE_ABS_OPEN_MIN    50   // Tuned for the new 12-bit CIC resolution
#define GATE_ABS_CLOSE_MIN   20   // Closes securely when you stop speaking

// GATE_ATTACK_STEP : instant attack — gate opens in ONE chunk (16 ms).
#define GATE_ATTACK_STEP    256

// GATE_RELEASE_STEP : slow release so word-ends fade naturally (~1 s tail).
#define GATE_RELEASE_STEP     4
// -----------------------------------------------------------------------

uint16_t pdm_rx_buf[PDM_BUF_SIZE];
uint16_t pcm_tx_buf[PCM_BUF_SIZE];

// -----------------------------------------------------------------------
// CIC Filter State (3rd order, decimation = 16)
// -----------------------------------------------------------------------
static uint32_t cic_i1 = 0, cic_i2 = 0, cic_i3 = 0;
static uint32_t cic_c1_d = 0, cic_c2_d = 0, cic_c3_d = 0;

// Fast DC tracker in Q5 fixed-point (High-Pass Filter at ~80 Hz)
// With CIC, silence naturally centers near 0.
static int32_t dc_q5 = 0;

// Soft-knee expander state.
static int32_t gate_q8       = 0;     // Current gate gain Q8 [0..256]
static int32_t energy_lp     = 0;     // Asymmetric energy envelope follower
static int32_t noise_floor_lp = 1024; // Adaptive noise floor; starts high to prevent
                                      // false-opens before the estimate has converged.

// -----------------------------------------------------------------------
// Acoustic Feedback Suppression (AFC) Delay Line
// -----------------------------------------------------------------------
#define AFC_DELAY_LEN 256
static int16_t afc_delay[AFC_DELAY_LEN] = {0};
static int afc_write_idx = 0;

// -----------------------------------------------------------------------
// Phase 4: Acoustic Echo Cancellation (AEC)
// -----------------------------------------------------------------------
#define AEC_TAPS 256
static float aec_w[AEC_TAPS] = {0};
static float aec_x[AEC_TAPS] = {0};
static int aec_idx = 0;
static float aec_mu = 0.05f; // NLMS Learning rate

void Process_DSP_Chunk(uint16_t *pdm_in, uint16_t *pcm_out)
{
    int32_t sum_abs = 0;
    int32_t zcr_count = 0; // Zero-Crossing Rate counter for VAD
    static int32_t prev_centered = 0;
    static uint32_t sweep = 0;

    // -----------------------------------------------------------------------
    // Automatic Gain Control (AGC) Target & Smoothing
    // -----------------------------------------------------------------------
    #define AGC_TARGET 3000000 // FULL VOLUME: 10x louder than before!
    static int32_t current_agc_mult = 10;
    
    int32_t target_agc_mult = 10; 
    if (gate_q8 > 0 && energy_lp > 0) {
        target_agc_mult = AGC_TARGET / energy_lp;
        if (target_agc_mult > 200) target_agc_mult = 200; // Allow extreme boost for quiet whispers
        if (target_agc_mult < 2)  target_agc_mult = 2;   
    }
    // Smooth AGC transition (TC ≈ 8 chunks = 128 ms)
    current_agc_mult += (target_agc_mult - current_agc_mult) >> 3;

    for (int i = 0; i < PCM_HALF; i++)
    {
#if 0
        // -------------------------------------------------------------------
        // Phase 4.1 - Synthetic Siren Generator (Far-end signal)
        // -------------------------------------------------------------------
        sweep++;
        if (sweep > 16000) sweep = 0;
        // Sweep frequency from 500 Hz to 1.5 kHz
        uint32_t freq = 500 + (sweep > 8000 ? (16000 - sweep) : sweep) * 1000 / 8000;
        static uint32_t siren_phase = 0;
        siren_phase += (uint32_t)(freq * 268435.456f); // Phase step for 16kHz
        
        uint32_t tri = (siren_phase >> 16);
        if (tri > 32767) tri = 65535 - tri;
        int32_t raw_siren = (int32_t)tri - 16384; 
        
        // Low-pass filter the siren so it sounds smooth through the speaker
        static int32_t siren_lp = 0;
        siren_lp = (siren_lp * 3 + raw_siren) / 4;
#endif

        // -------------------------------------------------------------------
        // Phase 4.2 - Microphone Input
        // -------------------------------------------------------------------
        uint16_t word = pdm_in[i];

        // Step 1 - CIC Integrator (runs 16 times per PCM sample)
        // This converts the 1-bit PDM stream into a high-resolution signal
        for (int b = 15; b >= 0; b--)
        {
            uint32_t val = (word & (1 << b)) ? 1 : (uint32_t)-1;
            cic_i1 += val;
            cic_i2 += cic_i1;
            cic_i3 += cic_i2;
        }

        // Step 2 - CIC Comb (runs 1 time per PCM sample)
        uint32_t c1 = cic_i3 - cic_c1_d; cic_c1_d = cic_i3;
        uint32_t c2 = c1 - cic_c2_d;     cic_c2_d = c1;
        uint32_t c3 = c2 - cic_c3_d;     cic_c3_d = c2;

        // c3 theoretical max is 16^3 = 4096 (12-bit audio resolution!).
        int32_t raw = (int32_t)c3;

        // Step 3 – Fast DC tracker (High-Pass Filter at ~80 Hz)
        // This removes low-frequency room rumble, AC hum, and breath pops (boominess),
        // which drastically improves the intelligibility and clarity of speech!
        dc_q5 += raw - (dc_q5 >> 5);

        // Step 4 – Center: remove DC, keep AC (speech)
        int32_t centered = raw - (dc_q5 >> 5);

#if 0
        // -------------------------------------------------------------------
        // Phase 4.3 - NLMS Adaptive Filter (Acoustic Echo Cancellation)
        // -------------------------------------------------------------------
        aec_x[aec_idx] = (float)siren_lp; // The speaker signal bouncing around the room
        float near_end = (float)centered; // The raw microphone signal picking up the echo
        
        float echo_est = 0.0f;
        float norm_x = 0.0f;
        
        int j_idx = aec_idx;
        for(int j = 0; j < AEC_TAPS; j++) {
            float xj = aec_x[j_idx];
            echo_est += aec_w[j] * xj;
            norm_x += xj * xj;
            
            j_idx--;
            if (j_idx < 0) j_idx = AEC_TAPS - 1;
        }

        // Subtract the acoustic echo from the microphone
        float error = near_end - echo_est;

        // Adapt the filter weights to learn the physical acoustics of the room
        float step = (aec_mu / (norm_x + 1e-6f)) * error;
        j_idx = aec_idx;
        for(int j = 0; j < AEC_TAPS; j++) {
            aec_w[j] += step * aec_x[j_idx];
            
            j_idx--;
            if (j_idx < 0) j_idx = AEC_TAPS - 1;
        }

        aec_idx++;
        if (aec_idx >= AEC_TAPS) aec_idx = 0;
        
        // Overwrite the microphone signal with the cleaned, echo-free signal!
        centered = (int32_t)error;
#endif

        // Step 5 – Accumulate raw energy & Zero-Crossing Rate (VAD)
        sum_abs += (centered < 0) ? -centered : centered;
        if ((centered > 0 && prev_centered <= 0) || (centered < 0 && prev_centered >= 0)) {
            zcr_count++;
        }
        prev_centered = centered;

        // Step 6 – Automatic Gain Control (AGC)
        // Dynamically adjusts gain so whispers and shouts output at the same volume!
        int32_t out = centered * current_agc_mult;

        // Step 6a - Mild Pre-emphasis (treble boost)
        // Reduced the boost from 0.5 to 0.25 so we don't accidentally amplify the high-frequency hiss.
        static int32_t prev_out = 0;
        int32_t preemph = out - (prev_out >> 2); // y[n] = x[n] - 0.25 * x[n-1]
        prev_out = out;
        out = preemph;

        // Step 6b - Lighter 2nd-Order Low-Pass Filter
        // We lightened the filter so the crisp consonants of your voice (s, t, k) can pass through
        // without getting muffled, but it still blocks the ultra-high frequency hiss!
        static int32_t out_lp1 = 0;
        static int32_t out_lp2 = 0;
        out_lp1 = (out_lp1 + out) >> 1; 
        out_lp2 = (out_lp2 + out_lp1) >> 1;
        out = out_lp2;

        // Soft clipper: prevents harsh digital distortion
        if (out > 24000) out = 24000 + (out - 24000) / 4;
        else if (out < -24000) out = -24000 + (out + 24000) / 4;

        // Step 6 – Apply soft-knee gate AFTER gain (smooth Q8 attenuation)
        // gate_q8=0 → muted, gate_q8=256 → full pass-through.
        // RE-ENABLED: This will completely silence the room noise when you aren't speaking.
        out = (out * gate_q8) >> 8;

        // Step 7 – Clamp to int16 range
        if (out >  32767) out =  32767;
        if (out < -32768) out = -32768;

#if 0
        // Step 8 – Play the SIREN out of the physical speaker (left & right channels)
        pcm_out[i * 2]     = (uint16_t)siren_lp;
        pcm_out[i * 2 + 1] = (uint16_t)siren_lp;
#else
        // Step 8 – Acoustic Feedback Suppression (Vibrato / Pitch Shifting)
        // To prevent the massive 10x amplified speaker from howling back into the mic,
        // we constantly shift the phase of the output. This destroys the feedback resonance!
        static uint32_t afc_phase = 0;
        afc_phase += 1342177; // ~5 Hz modulation
        uint32_t afc_tri = (afc_phase >> 16);
        if (afc_tri > 32767) afc_tri = 65535 - afc_tri;
        
        // Modulate delay between 50 and 150 samples
        int32_t delay = 100 + (((int32_t)afc_tri - 16384) * 50 / 16384); 
        
        int read_idx = afc_write_idx - delay;
        if (read_idx < 0) read_idx += AFC_DELAY_LEN;
        
        int16_t safe_out = afc_delay[read_idx];
        afc_delay[afc_write_idx] = (int16_t)out;
        afc_write_idx = (afc_write_idx + 1) % AFC_DELAY_LEN;

        // Play the pitch-shifted, feedback-proof microphone out of the speaker!
        pcm_out[i * 2]     = (uint16_t)safe_out;
        pcm_out[i * 2 + 1] = (uint16_t)safe_out;
#endif

        // Step 9 – SWV graph: flat=gated silence, waveform=active voice (echo-free!)
        if (i == PCM_HALF - 1) {
            graph_data  = (int16_t)out;
            graph_floor = (int16_t)(noise_floor_lp & 0x7FFF);  // noise floor diagnostic
        }
    }

    // -----------------------------------------------------------------------
    // Asymmetric energy envelope follower.
    // Attack: INSTANT — energy_lp snaps to sum_abs on the first chunk of sound.
    //   This ensures the gate decision on chunk N uses the actual energy of chunk N,
    //   not a lagged IIR average.  Without this, the gate misses short syllables
    //   because energy_lp only reaches the threshold after 2–3 chunks of build-up.
    // Decay: slow IIR (TC ≈ 16 chunks = 256 ms) so the gate stays open across
    //   brief inter-word pauses without abruptly cutting mid-sentence.
    // -----------------------------------------------------------------------
    if (sum_abs > energy_lp)
        energy_lp = sum_abs;                        // instant attack: respond in 1 chunk
    else
        energy_lp += (sum_abs - energy_lp) >> 4;   // slow decay:  TC ≈ 16 chunks = 256 ms

    // -----------------------------------------------------------------------
    // Adaptive noise floor.
    // When gate is fully closed → room is quiet → track energy as noise floor (fast).
    // When gate is open (possible speech) → update only downward, very slowly,
    //   so speech energy never inflates the noise floor estimate.
    // -----------------------------------------------------------------------
    if (gate_q8 <= 0)
    {
        // Confirmed silence: normal adaptive tracking, TC ≈ 64 chunks = ~1 s.
        noise_floor_lp += (energy_lp - noise_floor_lp) >> 6;
    }
    else if (energy_lp < noise_floor_lp)
    {
        // Gate open but energy dropped below floor (room got quieter during speech):
        // allow slow downward adjustment only.  TC ≈ 512 chunks = ~8 s.
        noise_floor_lp += (energy_lp - noise_floor_lp) >> 9;
    }
    if (noise_floor_lp < 32) noise_floor_lp = 32;  // safety floor

    // -----------------------------------------------------------------------
    // Soft-knee expander: compute target gate gain from energy vs noise floor.
    //
    //   energy ≤ close_thresh  →  knee = 0   (full mute)
    //   energy ≥ open_thresh   →  knee = 256 (full pass)
    //   between the two        →  knee linearly interpolated
    //
    // Because the gate is a CONTINUOUS RAMP (not a binary threshold), ambient
    // noise at energy ≈ noise_floor always produces knee = 0 and therefore
    // gate_q8 → 0, with no oscillation regardless of noise floor level.
    // -----------------------------------------------------------------------
    int32_t open_thresh  = noise_floor_lp * GATE_SNR_OPEN;
    int32_t close_thresh = noise_floor_lp * GATE_SNR_CLOSE;
    if (open_thresh  < GATE_ABS_OPEN_MIN)  open_thresh  = GATE_ABS_OPEN_MIN;
    if (close_thresh < GATE_ABS_CLOSE_MIN) close_thresh = GATE_ABS_CLOSE_MIN;

    // -----------------------------------------------------------------------
    // Voice Activity Detection (VAD) via Zero-Crossing Rate
    // -----------------------------------------------------------------------
    // Human speech at 16kHz in a 1024-sample chunk has a typical ZCR between 15 and 450.
    // If ZCR is outside this range, it's likely a mechanical rumble or pure hiss.
    int is_speech = (zcr_count > 15 && zcr_count < 450);
    if (!is_speech) {
        // If it's not human speech, make the gate 4x harder to open, ignoring loud noises!
        open_thresh *= 4; 
    }

    int32_t knee;  // target gate gain Q8
    if (energy_lp >= open_thresh)
        knee = 256;
    else if (energy_lp <= close_thresh)
        knee = 0;
    else
        knee = ((energy_lp - close_thresh) << 8) / (open_thresh - close_thresh);

    // Smoothly ramp gate_q8 toward knee with asymmetric attack/release.
    // This prevents abrupt changes at chunk boundaries (no click artifacts).
    if (knee > gate_q8)
    {
        gate_q8 += GATE_ATTACK_STEP;
        if (gate_q8 > knee) gate_q8 = knee;   // clamp to knee (don't overshoot)
    }
    else if (knee < gate_q8)
    {
        gate_q8 -= GATE_RELEASE_STEP;
        if (gate_q8 < knee) gate_q8 = knee;   // clamp to knee (don't undershoot)
    }
    if (gate_q8 > 256) gate_q8 = 256;
    if (gate_q8 <   0) gate_q8 = 0;
}

void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2)
        Process_DSP_Chunk(&pdm_rx_buf[0], &pcm_tx_buf[0]);
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2)
        Process_DSP_Chunk(&pdm_rx_buf[PDM_BUF_SIZE / 2], &pcm_tx_buf[PCM_BUF_SIZE / 2]);
}

#define CS43L22_I2C_ADDR 0x94

void CS43L22_WriteReg(uint8_t reg, uint8_t val) {
    uint8_t data[2] = {reg, val};
    HAL_I2C_Master_Transmit(&hi2c1, CS43L22_I2C_ADDR, data, 2, 100);
}

void CS43L22_Init(void) {
    // 1. Assert reset, then release to wake the DAC
    HAL_GPIO_WritePin(GPIOD, Audio_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(5);
    HAL_GPIO_WritePin(GPIOD, Audio_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(5);

    // 2. Keep powered down during configuration
    CS43L22_WriteReg(0x02, 0x01);

    // 3. Power Control 2: Headphone A+B ON, Speaker OFF
    CS43L22_WriteReg(0x04, 0xAF);

    // 4. Clocking Control: AUTO clock detection, MCLK/2 divider
    //    0x20 = b00100000: MCLKDIV2=0, SPEED=auto, VIDEOCLK=0, RATIO=auto, MCLK=MCLK
    CS43L22_WriteReg(0x05, 0x20);

    // 5. Interface Control: I2S Philips format, 16-bit data
    CS43L22_WriteReg(0x06, 0x04);

    // 6. Analog volume (PCM passthrough channels): 0dB
    CS43L22_WriteReg(0x0A, 0x00);  // PCMA Volume: 0 dB, not muted
    CS43L22_WriteReg(0x0B, 0x00);  // PCMB Volume: 0 dB, not muted

    // 7. Beep & Tone Configuration: disable beep generator, tone control off.
    //    *** BUG FIX: reg 0x1E is Beep & Tone Config, NOT Tone Control. ***
    //    0xC0 = bits[7:6]=11 = Continuous Beep ON (was causing hardware beep tone).
    //    0x00 = bits[7:6]=00 = Beep OFF. Tone Control register is 0x1F (left at default).
    CS43L22_WriteReg(0x1E, 0x00);  // Beep OFF, tone control disabled

    // 8. Master volume: +6.0 dB for extra hardware punch! (0x0C)
    CS43L22_WriteReg(0x20, 0x0C);  // Master A (Left)
    CS43L22_WriteReg(0x21, 0x0C);  // Master B (Right)

    // 9. Headphone volume: 0 dB effective
    CS43L22_WriteReg(0x22, 0x00);  // Headphone A (Left)
    CS43L22_WriteReg(0x23, 0x00);  // Headphone B (Right)

    // 10. Unmute headphone outputs
    CS43L22_WriteReg(0x1A, 0x00);  // Playback Control 2: unmuted

    // 11. Power up!  0x9E = Headphone always ON, speaker OFF, power up
    CS43L22_WriteReg(0x02, 0x9E);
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_HOST_Init();
  MX_I2S2_Init();
  /* USER CODE BEGIN 2 */
  // Start the Microphone DMA (Rx)
  HAL_I2S_Receive_DMA(&hi2s2, pdm_rx_buf, PDM_BUF_SIZE);
  
  // Start the Speaker DMA (Tx)
  HAL_I2S_Transmit_DMA(&hi2s3, pcm_tx_buf, PCM_BUF_SIZE);
  
  // Initialize the Audio DAC (must have I2S clocks running first!)
  CS43L22_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_USB_HOST_Process();

    /* USER CODE BEGIN 3 */
    // If the IDE debugger halted the MCU, the I2S hardware will overflow and crash the DMA.
    // This clears the Overrun (OVR) flag so the audio recovers instantly when resumed!
    if (SPI2->SR & SPI_SR_OVR) {
        volatile uint32_t tmpreg = SPI2->DR;
        tmpreg = SPI2->SR;
        (void)tmpreg;
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_I2S;
  PeriphClkInitStruct.PLLI2S.PLLI2SN = 192;
  PeriphClkInitStruct.PLLI2S.PLLI2SR = 2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_RX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_8K; // <-- FIXED: Restored to perfectly working clock
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s2.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_16K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CS_I2C_SPI_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BOOT1_Pin */
  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD4_Pin LD3_Pin LD5_Pin LD6_Pin
                           Audio_RST_Pin */
  GPIO_InitStruct.Pin = LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static void ITM_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  ITM->LAR = 0xC5ACCE55;
  ITM->TCR = ITM_TCR_ITMENA_Msk | ITM_TCR_SYNCENA_Msk | ITM_TCR_TSENA_Msk;
  ITM->TER = 1UL;
}

static void SWO_SendChar(uint8_t ch)
{
  if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U) return;
  if ((ITM->TCR & ITM_TCR_ITMENA_Msk) == 0U) return;
  if ((ITM->TER & 1UL) == 0U) return;
  while (ITM->PORT[0].u32 == 0U)
  {
  }
  ITM->PORT[0].u8 = ch;
}

static char NibbleToHex(uint8_t nibble)
{
  nibble &= 0x0FU;
  return (nibble < 10U) ? ('0' + nibble) : ('A' + nibble - 10U);
}

static void SendPDMDataToSWO(uint16_t *buf, uint32_t len)
{
  for (uint32_t i = 0U; i < len; ++i)
  {
    uint16_t value = buf[i];
    for (int shift = 12; shift >= 0; shift -= 4)
    {
      SWO_SendChar((uint8_t)NibbleToHex((value >> shift) & 0xFU));
    }
    SWO_SendChar('\r');
    SWO_SendChar('\n');
  }
  SWO_SendChar('\n');
}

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
