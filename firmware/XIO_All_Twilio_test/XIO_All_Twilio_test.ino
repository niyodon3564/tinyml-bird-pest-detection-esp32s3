/*
 * XIO_All_Twilio_test.ino
 * TinyML bird-pest detection on ESP32-S3 -- EXPERIMENTAL PROTOTYPE
 *
 * Purpose : Real-time acoustic classification of 11 bird/background classes
 *           on-device (MFCC features + LightGBM, 275 trees) with SMS/WhatsApp
 *           alerts via Twilio when a pest species is detected.
 * Authors : Pacifique Niyongabire and Micheline Kazeneza.
 * Hardware: Seeed Studio XIAO ESP32S3 (Sense) with on-board PDM microphone
 *           (PDM CLK = GPIO42, PDM DATA = GPIO41), on-board LED on GPIO21.
 * Build   : Arduino IDE, ESP32 Arduino core 2.0.14, board "XIAO_ESP32S3",
 *           PSRAM "OPI PSRAM". Copy config_example.h to config.h first.
 *
 * Pipeline:
 *  1. Audio capture: 3 s clips from the PDM microphone at 16 kHz.
 *  2. Feature extraction: framing (512 samples, 50% overlap), Hamming window,
 *     FFT, 20-band mel filterbank (500-7000 Hz), 10 MFCCs + deltas.
 *  3. Classification: LightGBM model (bird_detection_model.h), 11 classes,
 *     pest / beneficial / non-bird mapping.
 *  4. Alert logic: >75% confidence on >=3 frames, 2 consecutive positive clips,
 *     30 s cooldown between alerts.
 *  5. Notifications: SMS + WhatsApp via Twilio REST API, up to 3 attempts each.
 *
 * Known limitation: see README ("Known limitations") -- the per-frame
 * features fed to the model differ from the clip-level features used in training.
 */
#include <Arduino.h>
#include "driver/i2s.h"
#include <math.h>
#include <vector>
#include <algorithm>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <esp_task_wdt.h>
#include "bird_detection_model.h"
#include "mel_filterbank.h"

// Wi-Fi and Twilio credentials live in config.h (not committed).
// Copy config_example.h to config.h and fill in your own values.
#include "config.h"

// Audio Configuration
#define I2S_PORT          I2S_NUM_0
#define I2S_SAMPLE_RATE   16000
#define I2S_BITS          I2S_BITS_PER_SAMPLE_16BIT
#define I2S_CHANNELS      I2S_CHANNEL_FMT_ONLY_LEFT
#define I2S_BUFFER_SIZE   512
#define I2S_WS_PIN        42    // PDM Clock (CLK)
#define I2S_SD_PIN        41    // PDM Data (DATA)

// Recording parameters
#define RECORDING_DURATION_MS 3000
#define SAMPLES_PER_RECORDING (I2S_SAMPLE_RATE * RECORDING_DURATION_MS / 1000)
#define FRAME_SIZE        512
#define OVERLAP_SIZE      256
#define FFT_SIZE          FRAME_SIZE

// Detection parameters
#define DETECTION_THRESHOLD 0.75f
#define MIN_ENERGY_THRESHOLD 0.008f       
#define MAX_ENERGY_THRESHOLD 0.5f          
#define MIN_SPECTRAL_CENTROID 800.0f
#define MAX_SPECTRAL_CENTROID 12000.0f    
#define MIN_DETECTION_FRAMES 3
#define ALERT_PIN           21
#define MAX_NOTIFICATION_ATTEMPTS 3
#define NOTIFICATION_COOLDOWN 30000 // 30 seconds

// Global variables
static float* recording_buffer = nullptr;
static int recording_index = 0;
static bool is_recording = false;
static bool is_processing = false;
static int bird_detection_counter = 0;
static unsigned long last_notification_time = 0;

static float audio_buf[FRAME_SIZE];
static float prev_buf[OVERLAP_SIZE];
static float fft_real[FFT_SIZE], fft_imag[FFT_SIZE];
static float power_spec[FFT_SIZE/2];
static float mel_energies[N_MELS];  // Changed from MEL_BANDS to N_MELS
static float mfcc[N_MFCC];
static float mfcc_hist[5][N_MFCC];
static float delta_hist[5][N_MFCC];
static int hist_ptr = 0;
static int delta_ptr = 0;
static int frames_seen = 0;

// Base64 encoding function
String base64Encode(String input) {
  const char* chars = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  String output = "";
  int i = 0;
  
  while (i < input.length()) {
    int a = input[i++];
    int b = (i < input.length()) ? input[i++] : 0;
    int c = (i < input.length()) ? input[i++] : 0;
    
    int triple = (a << 16) | (b << 8) | c;
    
    output += chars[(triple >> 18) & 0x3F];
    output += chars[(triple >> 12) & 0x3F];
    output += (i - 2 < input.length()) ? chars[(triple >> 6) & 0x3F] : '=';
    output += (i - 1 < input.length()) ? chars[triple & 0x3F] : '=';
  }
  
  return output;
}

bool sendSMS(const char* to_number, const char* message) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Cannot send SMS - WiFi not connected");
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  
  String url = "https://api.twilio.com/2010-04-01/Accounts/";
  url += account_sid;
  url += "/Messages.json";
  
  if (!http.begin(client, url)) {
    Serial.println("Failed to begin HTTP connection");
    return false;
  }
  
  String auth = String(account_sid) + ":" + String(auth_token);
  String authHeader = "Basic " + base64Encode(auth);
  
  http.addHeader("Authorization", authHeader);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  
  String postData = "From=" + String(sms_from) + 
                   "&To=" + String(to_number) + 
                   "&Body=" + String(message);
  
  int httpResponseCode = http.POST(postData);
  
  bool success = false;
  if (httpResponseCode > 0) {
    String response = http.getString();
    if (httpResponseCode == 200 || httpResponseCode == 201) {
      Serial.println("SMS sent successfully");
      success = true;
    } else {
      Serial.print("SMS failed with HTTP ");
      Serial.println(httpResponseCode);
      Serial.println(response);
    }
  } else {
    Serial.print("SMS failed with error: ");
    Serial.println(http.errorToString(httpResponseCode));
  }
  
  http.end();
  return success;
}


bool sendWhatsApp(const char* to_number, const char* message) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Cannot send WhatsApp - WiFi not connected");
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure(); // For testing (replace with proper cert in production)
  HTTPClient http;
  
  String url = "https://api.twilio.com/2010-04-01/Accounts/";
  url += account_sid;
  url += "/Messages.json";
  
  if (!http.begin(client, url)) {
    Serial.println("Failed to begin HTTP connection");
    return false;
  }
  
  // Authentication (keep your existing secure method)
  String auth = String(account_sid) + ":" + String(auth_token);
  String authHeader = "Basic " + base64Encode(auth);
  
  http.addHeader("Authorization", authHeader);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  
  // URL Encoding
  String encodedFrom = String(whatsapp_from);
  String encodedTo = "whatsapp:" + String(to_number);
  
  encodedFrom.replace("+", "%2B");
  encodedTo.replace("+", "%2B");

   // Enhanced URL encoding
  String encodedBody = String(message);
  encodedBody.replace("%", "%25"); // Must be first!
  encodedBody.replace(" ", "%20");
  encodedBody.replace("\n", "%0A");
  encodedBody.replace("!", "%21");
  encodedBody.replace("(", "%28");
  encodedBody.replace(")", "%29");
  encodedBody.replace(":", "%3A");
  encodedBody.replace("+", "%2B");
  
  
  String postData = "From=" + encodedFrom + 
                   "&To=" + encodedTo + 
                   "&Body=" + encodedBody;
  
  int httpResponseCode = http.POST(postData);
  
  bool success = false;
  if (httpResponseCode > 0) {
    String response = http.getString();
    if (httpResponseCode == 200 || httpResponseCode == 201) {
      Serial.println("WhatsApp sent successfully");
      success = true;
    } else {
      Serial.print("WhatsApp failed with HTTP ");
      Serial.println(httpResponseCode);
      Serial.println(response);
    }
  } else {
    Serial.print("WhatsApp failed with error: ");
    Serial.println(http.errorToString(httpResponseCode));
  }
  
  http.end();
  return success;
}


//Dynamic function
void sendNotification(const String& species, float confidence) {
  // Cooldown check
  if (millis() - last_notification_time < NOTIFICATION_COOLDOWN) {
    Serial.println("Notification cooldown active");
    return;
  }

  // Build message once (consistent across platforms)
  String dynamicMsg = "🚨 BIRD PEST DETECTION ALERT!\n Dear farmer,\n Our AI system detected "+species+" (Confidence: " + String(confidence, 1)+"%) in your field.\n This is a precautionary alert to help you take timely action.\n Thank you for your attention.";

  Serial.println("Attempting to send notifications...");
  
  bool sms_sent = false;
  bool whatsapp_sent = false;
  
  // Retry logic (3 attempts max)
  for (int attempt = 0; attempt < MAX_NOTIFICATION_ATTEMPTS; attempt++) {
    if (!sms_sent) {
      sms_sent = sendSMS(phone_number, dynamicMsg.c_str());
      if (!sms_sent) {
        Serial.print("SMS attempt ");
        Serial.print(attempt + 1);
        Serial.println(" failed");
        delay(2000 * (attempt + 1)); // Exponential backoff
      }
    }
    
    if (!whatsapp_sent) {
      whatsapp_sent = sendWhatsApp(phone_number, dynamicMsg.c_str());
      if (!whatsapp_sent) {
        Serial.print("WhatsApp attempt ");
        Serial.print(attempt + 1);
        Serial.println(" failed");
        delay(2000 * (attempt + 1));
      }
    }
    
    if (sms_sent && whatsapp_sent) break;
  }

  // Notification success handling
  if (sms_sent || whatsapp_sent) {
    last_notification_time = millis();
    bird_detection_counter = 0;
    
    // Visual alert
    digitalWrite(ALERT_PIN, HIGH);
    delay(500);
    digitalWrite(ALERT_PIN, LOW);
    
    Serial.println("Notification cycle completed");
  } else {
    Serial.println("All notification attempts failed");
  }
}


// Audio processing functions
void apply_hamming(float *buf, int N) {
  for (int i = 0; i < N; i++) {
    buf[i] *= (0.54f - 0.46f * cosf(2.0f * PI * i / (N - 1)));
  }
}

int bit_reverse(int num, int bits) {
  int reversed = 0;
  for (int i = 0; i < bits; i++) {
    reversed = (reversed << 1) | (num & 1);
    num >>= 1;
  }
  return reversed;
}

void compute_fft(float *real, float *imag, int N) {
  int bits = 0;
  int temp = N;
  while (temp > 1) {
    bits++;
    temp >>= 1;
  }
  
  for (int i = 0; i < N; i++) {
    int j = bit_reverse(i, bits);
    if (i < j) {
      float temp_r = real[i];
      real[i] = real[j];
      real[j] = temp_r;
      temp_r = imag[i];
      imag[i] = imag[j];
      imag[j] = temp_r;
    }
  }
  
  for (int len = 2; len <= N; len <<= 1) {
    float angle = -2.0f * PI / len;
    float wlen_r = cosf(angle);
    float wlen_i = sinf(angle);
    
    for (int i = 0; i < N; i += len) {
      float w_r = 1.0f;
      float w_i = 0.0f;
      
      for (int j = 0; j < len / 2; j++) {
        int u = i + j;
        int v = i + j + len / 2;
        
        float u_r = real[u];
        float u_i = imag[u];
        float v_r = real[v] * w_r - imag[v] * w_i;
        float v_i = real[v] * w_i + imag[v] * w_r;
        
        real[u] = u_r + v_r;
        imag[u] = u_i + v_i;
        real[v] = u_r - v_r;
        imag[v] = u_i - v_i;
        
        float next_w_r = w_r * wlen_r - w_i * wlen_i;
        float next_w_i = w_r * wlen_i + w_i * wlen_r;
        w_r = next_w_r;
        w_i = next_w_i;
      }
    }
  }
}

void compute_power_spectrum(const float *real, const float *imag, float *power, int N) {
  for (int k = 0; k < N/2; k++) {
    power[k] = real[k]*real[k] + imag[k]*imag[k];
  }
}

float calculate_spectral_centroid(const float *power_spectrum, int N, int sample_rate) {
  float weighted_sum = 0.0f;
  float magnitude_sum = 0.0f;
  
  for (int k = 1; k < N/2; k++) {
    float frequency = (float)k * sample_rate / N;
    float magnitude = sqrtf(power_spectrum[k]);
    weighted_sum += frequency * magnitude;
    magnitude_sum += magnitude;
  }
  
  return (magnitude_sum > 0.0f) ? (weighted_sum / magnitude_sum) : 0.0f;
}

float calculate_rms_energy(const float *audio, int N) {
  float sum = 0.0f;
  for (int i = 0; i < N; i++) {
    sum += audio[i] * audio[i];
  }
  return sqrtf(sum / N);
}


void extract_39_features(const float *audio, float *feat_out, float *energy_out, float *centroid_out) {
    // Calculate RMS energy first
    *energy_out = calculate_rms_energy(audio, FRAME_SIZE);
    
    // 1) Prepare FFT buffers
    memcpy(fft_real, audio, sizeof(float) * FRAME_SIZE);
    memset(fft_imag, 0, sizeof(float) * FRAME_SIZE);
    apply_hamming(fft_real, FRAME_SIZE);
    compute_fft(fft_real, fft_imag, FRAME_SIZE);
    compute_power_spectrum(fft_real, fft_imag, power_spec, FRAME_SIZE);

    // Calculate spectral centroid
    *centroid_out = calculate_spectral_centroid(power_spec, FRAME_SIZE, I2S_SAMPLE_RATE);

    // 2) Apply mel filter bank
    apply_mel_filterbank(power_spec, mel_energies);

    // 3) DCT to get static MFCC coefficients
    extract_mfcc_coefficients(mel_energies, mfcc);

    // 4) Store in ring buffer for delta computation
    memcpy(mfcc_hist[hist_ptr], mfcc, sizeof(mfcc));
    hist_ptr = (hist_ptr + 1) % 5;
    if (frames_seen < 5) frames_seen++;

    // 5) Pack features: static + delta + delta-delta
    int idx = 0;
    
    // 5a) Static MFCC coefficients
    for (int i = 0; i < N_MFCC; i++) {  // Changed from NUM_MFCC to N_MFCC
        feat_out[idx++] = mfcc[i];
    }

    if (frames_seen < 5) {
        for (; idx < NUM_FEATURES*2; idx++) {
            feat_out[idx] = 0.0f;
        }
        return;
    }

    // 5b) Compute and store delta coefficients
    float delta[N_MFCC];  // Changed from NUM_MFCC to N_MFCC
    int i0 = (hist_ptr + 1) % 5;
    int i1 = (hist_ptr + 2) % 5;
    int i2 = (hist_ptr + 3) % 5;
    int i3 = (hist_ptr + 4) % 5;
    int i4 = (hist_ptr + 0) % 5;

    for (int k = 0; k < N_MFCC; k++) {  // Changed from NUM_MFCC to N_MFCC
        delta[k] = (2.0f * mfcc_hist[i4][k] + mfcc_hist[i3][k] 
                    - mfcc_hist[i1][k] - 2.0f * mfcc_hist[i0][k]) / 10.0f;
    }
    
    memcpy(delta_hist[delta_ptr], delta, sizeof(delta));
    delta_ptr = (delta_ptr + 1) % 5;

    for (int i = 0; i < N_MFCC; i++) {  // Changed from NUM_MFCC to N_MFCC
        feat_out[idx++] = delta[i];
    }

    // 5c) Compute delta-delta
    static int delta_frames_seen = 0;
    delta_frames_seen++;
    
    if (delta_frames_seen >= 5) {
        int j0 = (delta_ptr + 1) % 5;
        int j1 = (delta_ptr + 2) % 5;
        int j2 = (delta_ptr + 3) % 5;
        int j3 = (delta_ptr + 4) % 5;
        int j4 = (delta_ptr + 0) % 5;

        for (int k = 0; k < N_MFCC; k++) {  // Changed from NUM_MFCC to N_MFCC
            float delta2 = (2.0f * delta_hist[j4][k] + delta_hist[j3][k] 
                          - delta_hist[j1][k] - 2.0f * delta_hist[j0][k]) / 10.0f;
            feat_out[idx++] = delta2;
        }
    } else {
        for (int i = 0; i < N_MFCC; i++) {  // Changed from NUM_MFCC to N_MFCC
            feat_out[idx++] = 0.0f;
        }
    }
}


// Predict function for customized whatsapp message and SMS (donc pour envoyer le type et frequenc)
String predict(const std::vector<double>& features, float energy, float spectral_centroid) {
    // Convert features to float array
    float feature_array[NUM_FEATURES];
    for (int i = 0; i < NUM_FEATURES && i < features.size(); i++) {
        feature_array[i] = (float)features[i];
    }
    
    // Get model predictions
    float predictions[NUM_CLASSES];
    predict_bird(feature_array, predictions);
    
    // Get predicted class
    int predicted_class = get_predicted_class(predictions);
    float confidence = predictions[predicted_class] * 100; // Convert to percentage
    
    // Only return pest birds
    if (is_pest_bird(predicted_class)) {
        return String(get_bird_name(predicted_class)) + "|" + String(confidence, 1);
    }
    return "";
}


void setup_i2s_pdm() {
  i2s_config_t cfg = {
    .mode = i2s_mode_t(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM),
    .sample_rate = I2S_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  
  i2s_pin_config_t pins = {
    .bck_io_num = I2S_PIN_NO_CHANGE,
    .ws_io_num = I2S_WS_PIN,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD_PIN
  };
  
  ESP_ERROR_CHECK(i2s_driver_install(I2S_PORT, &cfg, 0, NULL));
  ESP_ERROR_CHECK(i2s_set_pin(I2S_PORT, &pins));
  ESP_ERROR_CHECK(i2s_zero_dma_buffer(I2S_PORT));
  ESP_ERROR_CHECK(i2s_start(I2S_PORT));
  
  // Clear initial buffer
  int16_t dummy[512];
  size_t bytes_read;
  for (int i = 0; i < 20; i++) {
    i2s_read(I2S_PORT, dummy, sizeof(dummy), &bytes_read, 100);
  }
}

void capture_audio_pdm(float *buf, int N) {
  int16_t tmp[N];
  size_t bytes_read = 0;
  
  esp_err_t result = i2s_read(I2S_PORT, tmp, N * sizeof(int16_t), &bytes_read, pdMS_TO_TICKS(100));
  
  if (result != ESP_OK || bytes_read == 0) {
    memset(buf, 0, N * sizeof(float));
    return;
  }
  
  int samples_read = bytes_read / sizeof(int16_t);
  
  for (int i = 0; i < N; i++) {
    if (i < samples_read) {
      buf[i] = (float)tmp[i] / 32768.0f;
    } else {
      buf[i] = 0.0f;
    }
  }
}


void start_recording() {
  if (recording_buffer == nullptr) return;
  
  recording_index = 0;
  is_recording = true;
  is_processing = false;
  memset(recording_buffer, 0, SAMPLES_PER_RECORDING * sizeof(float));
  
  // Reset analysis state
  memset(mfcc_hist, 0, sizeof(mfcc_hist));
  memset(delta_hist, 0, sizeof(delta_hist));
  hist_ptr = 0;
  delta_ptr = 0;
  frames_seen = 0;
  
  digitalWrite(ALERT_PIN, HIGH);
}


void stop_recording() {
  is_recording = false;
  is_processing = true;
  digitalWrite(ALERT_PIN, LOW);
}


bool process_recorded_audio() {
    if (recording_buffer == nullptr || recording_index == 0) return false;
    
    int bird_frames = 0;
    float total_confidence = 0;
    String last_species = "";
    
    for (int start = 0; start <= recording_index - FRAME_SIZE; start += FRAME_SIZE - OVERLAP_SIZE) {
        memcpy(audio_buf, recording_buffer + start, FRAME_SIZE * sizeof(float));
        
        float energy, spectral_centroid;
        float feat[NUM_FEATURES*2];
        extract_39_features(audio_buf, feat, &energy, &spectral_centroid);
        
        std::vector<double> df(NUM_FEATURES*2);
        for (int i = 0; i < NUM_FEATURES*2; i++) df[i] = feat[i];
        
        String detection_result = predict(df, energy, spectral_centroid);
        if (detection_result != "") {
            int split_pos = detection_result.indexOf('|');
            last_species = detection_result.substring(0, split_pos);
            float confidence = detection_result.substring(split_pos+1).toFloat();
            
            if (confidence > DETECTION_THRESHOLD * 100) {
                bird_frames++;
                total_confidence += confidence;
                Serial.printf("Detected %s (Confidence: %.1f%%)\n", 
                             last_species.c_str(), confidence);
            }
        }
    }

    if (bird_frames >= MIN_DETECTION_FRAMES) {
        float avg_confidence = total_confidence / bird_frames;
        bird_detection_counter++;
        Serial.printf("Bird detection counter: %d\n", bird_detection_counter);
        
        if (bird_detection_counter >= 2) {
            sendNotification(last_species, avg_confidence);
            return true;
        }
    } else {
        bird_detection_counter = 0;
    }
    
    return false;
}


void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  
  pinMode(ALERT_PIN, OUTPUT);
  digitalWrite(ALERT_PIN, LOW);
  
  // Initialize WiFi
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);
  
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);
  
  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startTime < 20000) {
    delay(500);
    Serial.print(".");
  }
  
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFailed to connect to WiFi!");
    ESP.restart();
  }
  
  Serial.println("\nWiFi connected!");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  
  // Initialize I2S
  setup_i2s_pdm();
  
  // Allocate recording buffer
  recording_buffer = (float*)heap_caps_malloc(SAMPLES_PER_RECORDING * sizeof(float), MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
  if (recording_buffer == nullptr) {
    Serial.println("Failed to allocate recording buffer!");
    ESP.restart();
  }
  
  // Enable watchdog
  esp_task_wdt_init(30, true);
  
  Serial.println("System initialized. Starting recording...");
  start_recording();
}

void loop() {
  esp_task_wdt_reset();
  
  // Check WiFi periodically
  static unsigned long lastWifiCheck = 0;
  if (millis() - lastWifiCheck > 10000) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi disconnected! Reconnecting...");
      WiFi.reconnect();
      delay(1000);
    }
    lastWifiCheck = millis();
  }
  
  if (is_recording) {
    int samples_to_read = min(I2S_BUFFER_SIZE, SAMPLES_PER_RECORDING - recording_index);
    
    if (samples_to_read > 0) {
      capture_audio_pdm(recording_buffer + recording_index, samples_to_read);
      recording_index += samples_to_read;
      
      if (recording_index % (I2S_SAMPLE_RATE / 2) == 0) {
        float progress = (float)recording_index / SAMPLES_PER_RECORDING * 100.0f;
        Serial.printf("Recording: %.1f%%\n", progress);
      }
    }
    
    if (recording_index >= SAMPLES_PER_RECORDING) {
      stop_recording();
    }
  }
  else if (is_processing) {
    unsigned long start_time = millis();
    process_recorded_audio();
    Serial.printf("Processing took: %lu ms\n", millis() - start_time);
    
    delay(2000);
    start_recording();
  }
  
  delay(10);
}