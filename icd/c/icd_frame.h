/*
 * ICD çerçeveleme: [0xAA][0x55][MSG_ID][LEN][PAYLOAD...][CRC16 lo][CRC16 hi]
 *
 * Mesaj içerikleri (struct'lar) icd/messages.yaml'dan üretilir; bu dosya
 * yalnız çerçeveyi kurar ve çözer. Python karşılığı: icd/frame.py.
 * Donanımdan bağımsızdır: hem firmware'de hem host testlerinde derlenir.
 */
#ifndef ICD_FRAME_H
#define ICD_FRAME_H

#include <stdint.h>
#include "icd_messages.h"

#define ICD_CRC_INIT       0xFFFFu
#define ICD_FRAME_OVERHEAD 6u /* sync 2 + id 1 + len 1 + crc 2 */
#define ICD_MAX_FRAME      (ICD_MAX_PAYLOAD + ICD_FRAME_OVERHEAD)

/* CRC16 CCITT-FALSE (poly 0x1021). Parça parça hesap için önceki crc verilir;
 * baştan başlarken ICD_CRC_INIT. */
uint16_t icd_crc16(const uint8_t *data, uint32_t len, uint16_t crc);

/* payload'ı çerçeveler, out'a yazar. Dönen değer çerçeve boyu; out_size
 * yetmezse 0. */
uint32_t icd_encode(uint8_t msg_id, const void *payload, uint8_t len,
                    uint8_t *out, uint32_t out_size);

typedef struct {
    uint8_t state;
    uint8_t msg_id;
    uint8_t len;
    uint8_t idx;
    uint16_t crc_rx;
    uint8_t payload[ICD_MAX_PAYLOAD];
    uint32_t crc_errors; /* CRC tutmayan çerçeve */
    uint32_t len_errors; /* LEN > ICD_MAX_PAYLOAD */
} icd_parser_t;

void icd_parser_init(icd_parser_t *p);

/* Bayt bayt besle. Geçerli bir çerçeve tamamlandığında 1 döner; o anda
 * p->msg_id, p->len ve p->payload okunabilir (bir sonraki feed'e kadar).
 * Hatalı çerçevede sayaç artar ve çözücü yeniden sync aramaya döner. */
int icd_parser_feed(icd_parser_t *p, uint8_t byte);

#endif
