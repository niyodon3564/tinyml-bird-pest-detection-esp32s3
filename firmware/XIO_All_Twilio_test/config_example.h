/*
 * config_example.h -- credentials template for XIO_All_Twilio_test.ino
 *
 * 1. Copy this file to config.h (same folder).
 * 2. Fill in your own values.
 * config.h is listed in .gitignore and must never be committed.
 */
#ifndef CONFIG_H
#define CONFIG_H

// Wi-Fi (2.4 GHz network)
const char* ssid     = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";

// Twilio credentials (https://console.twilio.com)
const char* account_sid = "YOUR_TWILIO_ACCOUNT_SID";
const char* auth_token  = "YOUR_TWILIO_AUTH_TOKEN";

// Phone numbers, E.164 format (e.g. +15551234567)
const char* phone_number  = "+RECIPIENT_PHONE_NUMBER";        // alert recipient
const char* sms_from      = "+YOUR_TWILIO_SMS_NUMBER";        // Twilio SMS sender
const char* whatsapp_from = "whatsapp:+TWILIO_WHATSAPP_NUMBER"; // e.g. Twilio WhatsApp sandbox number

#endif // CONFIG_H
