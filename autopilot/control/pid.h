/*
 * Basit PID (DESIGN.md Karar 12).
 *
 * Türev ölçümden alınır (referans basamağında türev tekmesi olmasın).
 * Anti-windup: çıkış doymuşken integral o yöne büyümez (koşullu integral).
 * Sezgi: P "şimdiki hatayı" düzeltir, I "hep var olan" hatayı (ör. trim için
 * gereken sabit elevator) öğrenir, D "hata hangi hızla değişiyor"a bakıp
 * frenler.
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float out_min, out_max;
    float integ;
    float prev_meas;
    int has_prev;
} pid_ctrl;

void pid_init(pid_ctrl *c, float kp, float ki, float kd, float out_min, float out_max);
void pid_reset(pid_ctrl *c);
/* ff: ileri besleme, doğrudan çıkışa eklenir. */
float pid_step(pid_ctrl *c, float ref, float meas, float dt, float ff);

#endif
