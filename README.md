# TinyML Bird-Pest Detection on ESP32-S3 — Experimental Prototype

Real-time acoustic detection of 11 bird/background classes on a Seeed XIAO ESP32-S3, with SMS/WhatsApp alerts to farmers.

## Motivation

Grain-eating pest birds such as the red-billed Quelea cause significant crop losses on smallholder farms. Monitoring fields by hand is labour-intensive and costly. A low-cost microcontroller that listens for pest-bird calls and alerts the farmer could make monitoring cheaper and more timely.

## How it works

Everything runs on the microcontroller; only the alert is sent over the network.

```
PDM microphone (16 kHz, 3 s clips)
  → framing (512 samples, 50% overlap) + Hamming window + FFT
  → mel filterbank (20 bands, 500–7000 Hz)
  → MFCCs (10 coefficients) + deltas
  → on-device LightGBM classifier (275 trees, 11 classes)
  → species + confidence printed on Serial
  → if a pest species is detected: SMS + WhatsApp alert via Twilio over Wi-Fi
```

**Classes** (from `bird_detection_model.h`):

| Class | Type | Class | Type |
|---|---|---|---|
| Bronze Mannikin | pest | Quelea | pest |
| Canary | beneficial | Red Firefinch | pest |
| Cisticola | beneficial | Village Weaver | pest |
| Common Waxbill | pest | Yellow Bishop | pest |
| Grey Seedeater | pest | Nightingale | beneficial |
| Background/Other | non-bird | | |

**Alert logic** (constants in the sketch): a 3 s clip counts as a detection when at least 3 frames are classified as a pest species with more than 75% confidence. An alert is sent after 2 consecutive positive clips, with a 30 s cooldown between alerts and up to 3 attempts per channel. The on-board LED (GPIO21) is on while the device records and blinks when an alert is sent.

## Repository layout

```
firmware/XIO_All_Twilio_test/
  XIO_All_Twilio_test.ino   main sketch: audio capture, features, inference, alerts
  bird_detection_model.h    LightGBM model exported to C (275 trees, 11 classes)
  mel_filterbank.h          mel filterbank, DCT matrix and MFCC helpers
  config_example.h          credentials template (copy to config.h)
```

The training audio is not included in this repository.

## Hardware and setup

**Hardware:** Seeed Studio XIAO ESP32S3 Sense, using its on-board PDM microphone (CLK = GPIO42, DATA = GPIO41). No extra wiring is needed. You need a 2.4 GHz Wi-Fi network and a Twilio account to send alerts.

**Build with Arduino IDE:**

1. Install the Arduino IDE and add the Espressif ESP32 board package. Under *Boards Manager* → *esp32 by Espressif Systems*, choose version **2.0.14** (the sketch uses the legacy `driver/i2s.h` API).
2. Open `firmware/XIO_All_Twilio_test/XIO_All_Twilio_test.ino`.
3. Copy `config_example.h` to `config.h` in the same folder and fill in your Wi-Fi and Twilio credentials. `config.h` is git-ignored.
4. Select *Tools* → *Board* → **XIAO_ESP32S3**, and *Tools* → *PSRAM* → **OPI PSRAM**.
5. Upload, then open the Serial Monitor at **115200 baud**.

All libraries used (`WiFi`, `HTTPClient`, `WiFiClientSecure`, I2S driver, task watchdog) ship with the ESP32 core; no extra libraries are needed.

> Note: the HTTPS client uses `setInsecure()` (no TLS certificate check). This is acceptable for a prototype but not for deployment.

## Status

**Experimental research prototype.** Accuracy has not been formally evaluated on the device, and no latency, memory or power figures are reported here. At run time the sketch prints how long each clip takes to process (`Processing took: … ms`).

## Known limitations

- **Feature mismatch between training and inference.** The model was trained on 20 clip-level features: the mean and spread of 10 MFCCs over a 3 s clip (see `calculate_mfcc_statistics()` in `mel_filterbank.h`). The sketch currently feeds per-frame MFCCs and deltas instead, so predictions may not match training conditions.
  *Planned fix:* aggregate MFCC statistics over the 3 s clip before inference.
- Credentials are compiled into the firmware. Use a dedicated Twilio sub-account or key, and rotate it if a device is lost.
- TLS certificate verification is disabled (see the note above).

## Context

Developed during my work on acoustic bird-pest monitoring for smallholder agriculture. For the related peer-reviewed study (a different, CNN-based model), see Kazeneza et al., *PeerJ Computer Science*, 2026: https://doi.org/10.7717/peerj-cs.3925. This repository does not implement the published model.

## Authors

Authors: Pacifique Niyongabire and Micheline Kazeneza.

Repository maintained by Pacifique Niyongabire ([github.com/niyodon3564](https://github.com/niyodon3564)).

## License

MIT; see [LICENSE](LICENSE).
