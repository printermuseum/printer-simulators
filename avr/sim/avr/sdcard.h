/* sdcard.h - an SD card on the SPI bus, reading and writing an image file. Firmware that sends CMD8 gets an SDHC card (block numbers);
   firmware that never does gets an old card of up to 2 GB (byte addresses), the only kind such firmware can use. */
#ifndef SDCARD_H
#define SDCARD_H
static FILE *sd_img; static int sd_cs = 1, sd_in = 0; static uint8_t sd_cmd[6]; static int sd_cn, sd_acmd, sd_ready, sd_hc;
static uint8_t sd_out[1100]; static int sd_ol, sd_oi, sd_multi, sd_wr, sd_wn; static uint32_t sd_blk; static uint8_t sd_wb[514];
static unsigned long sd_reads, sd_writes; static uint8_t *sd_seen; static uint32_t sd_nblk; /* which blocks were read */
static void sd_unknown(int c);
static void sd_put(uint8_t b) { if (sd_ol < (int)sizeof sd_out) sd_out[sd_ol++] = b; }
/* CRC16 (CCITT) behind each data block: firmware that switches the check on (Prusa: SD_CHECK_AND_RETRY) refuses a block without it */
static void sd_crc(const uint8_t *b, int n) { uint16_t c = 0; for (int i = 0; i < n; i++) { c ^= (uint16_t)b[i] << 8; for (int k = 0; k < 8; k++) c = c & 0x8000 ? c << 1 ^ 0x1021 : c << 1; } sd_put(c >> 8); sd_put(c & 255); }
static void sd_block(uint32_t n) {
  uint8_t b[512]; memset(b, 0, 512); fseek(sd_img, (long)n * 512, SEEK_SET); if (fread(b, 1, 512, sd_img)) {}
  sd_put(0xff); sd_put(0xfe); for (int i = 0; i < 512; i++) sd_put(b[i]); sd_crc(b, 512); sd_reads++; if (n < sd_nblk) sd_seen[n] = 1;
}
static void sd_do(void) {
  int c = sd_cmd[0] & 0x3f; uint32_t a = (uint32_t)sd_cmd[1] << 24 | sd_cmd[2] << 16 | sd_cmd[3] << 8 | sd_cmd[4]; sd_ol = sd_oi = 0; sd_put(0xff);
  if (!sd_hc && (c == 17 || c == 18 || c == 24 || c == 25)) a /= 512;
  if (sd_acmd) { sd_acmd = 0;
    if (c == 41) { sd_ready = 1; sd_put(0); return; }
    if (c == 23) { sd_put(0); return; }
    if (c == 13) { sd_put(0); sd_put(0); sd_put(0xff); sd_put(0xfe); for (int i = 0; i < 66; i++) sd_put(0); return; } }
  switch (c) {
    case 0: sd_hc = 0; sd_ready = 0; sd_multi = 0; sd_wr = 0; sd_put(1); break;
    case 8: sd_hc = 1; sd_put(1); sd_put(0); sd_put(0); sd_put(1); sd_put(sd_cmd[4]); break;
    case 55: sd_acmd = 1; sd_put(!sd_ready); break;
    case 58: sd_put(0); sd_put(0xC0); sd_put(0xff); sd_put(0x80); sd_put(0); break;
    case 59: sd_put(!sd_ready); break;
    case 13: sd_put(0); sd_put(0); break;
    case 16: sd_put(0); break;
    case 9: case 10: { sd_put(0); sd_put(0xff); sd_put(0xfe); uint32_t cs = sd_nblk / 1024; if (cs) cs--;
      uint8_t csd[16] = {0x40, 0x0e, 0, 0x32, 0x5b, 0x59, 0, cs >> 8, cs & 255, 0x7f, 0x80, 0x0a, 0x40, 0, 0, 1}; for (int i = 0; i < 16; i++) sd_put(csd[i]); sd_crc(csd, 16); break; }
    case 17: sd_put(0); sd_block(a); break;
    case 18: sd_put(0); sd_blk = a; sd_multi = 1; sd_block(sd_blk++); break;
    case 12: sd_multi = 0; sd_put(0xff); sd_put(0); sd_put(0xff); break;
    case 24: sd_put(0); sd_blk = a; sd_wr = 1; sd_wn = -1; break;
    case 25: sd_put(0); sd_blk = a; sd_wr = 2; sd_wn = -1; break;
    case 32: case 33: case 38: sd_put(0); break;
    default: sd_put(4); sd_unknown(c);
  }
}
/* one byte from the processor, returns the card's byte */
static uint8_t sd_byte(uint8_t v) {
  uint8_t r = 0xff; if (sd_cs || !sd_in) return 0xff;
  if (sd_wr && sd_oi >= sd_ol) {
    if (sd_wn < 0) { if (v == 0xfe || v == 0xfc) sd_wn = 0; else if (v == 0xfd) { sd_wr = 0; } else if ((v & 0xC0) == 0x40 && sd_wr == 2) { sd_wr = 0; sd_cmd[0] = v; sd_cn = 1; } return 0xff; }
    sd_wb[sd_wn++] = v;
    if (sd_wn == 514) { fseek(sd_img, (long)sd_blk * 512, SEEK_SET); fwrite(sd_wb, 1, 512, sd_img); fflush(sd_img); sd_writes++; sd_blk++; sd_ol = sd_oi = 0; sd_put(5); sd_put(0); sd_wn = -1; if (sd_wr == 1) sd_wr = 0; }
    return 0xff;
  }
  if (sd_cn || (v & 0xC0) == 0x40) { sd_cmd[sd_cn++] = v; if (sd_cn == 6) { sd_cn = 0; sd_do(); } }
  else { if (sd_multi && sd_oi >= sd_ol) { sd_ol = sd_oi = 0; sd_block(sd_blk++); } if (sd_oi < sd_ol) r = sd_out[sd_oi++]; }
  return r;
}
#endif
