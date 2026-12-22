/*
 * Motor kontrol modülü: LR7843 MOSFET kapısı doğrudan GPIO1, LEDC PWM 20 kHz.
 *
 * - Duty artarken MOTOR_RAMP_MS içinde doğrusal rampa (yumuşak kalkış).
 * - Duty azalırken ve motor_stop'ta anında düşer.
 * - Motor 0'dan farklı bir duty'de MOTOR_TIMEOUT_MS kalırsa otomatik durur
 *   (her duty değişikliğinde süre yeniden başlar).
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#define MOTOR_PWM_GPIO      1
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_RAMP_MS       800
#define MOTOR_TIMEOUT_MS    30000

/* LEDC'yi kurar, motoru kapalı (duty 0) başlatır. */
esp_err_t motor_init(void);

/* Hedef duty'yi yüzde olarak ayarlar (0-100, dışı kırpılır). 0 → motor_stop. */
esp_err_t motor_set_duty(int percent);

/* Ondalıklı yüzde (tarama adımı 2.5 gibi). 0 → motor_stop. */
esp_err_t motor_set_duty_f(float percent);

/* Otomatik durma süresini değiştirir (ms). 0 → varsayılan MOTOR_TIMEOUT_MS.
 * Motor çalışıyorsa zamanlayıcı yeni süreyle hemen yeniden başlatılır.
 * Tarama bunu adım bütçesine göre uzatır; zaman aşımı hiçbir zaman tamamen
 * kapatılmaz. */
void motor_set_timeout_ms(uint32_t ms);

/* Duty'yi anında 0 yapar, rampayı ve zaman aşımını iptal eder. */
void motor_stop(void);

/* Son istenen hedef duty (yüzde). */
int motor_get_target_percent(void);

/* Son hedef duty değişikliğinin (set/stop) zamanı, esp_timer_get_time() µs. */
int64_t motor_get_change_us(void);

/* Otomatik durmaya kalan süre (ms); motor kapalıysa 0. */
uint32_t motor_get_remaining_ms(void);
