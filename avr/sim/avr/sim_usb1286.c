/* sim_usb1286.c - AT90USB1286 / AT90USB646 for simavr, which does not have them (Printrboard, Teensy++ 2.0).
 * Made from simavr's own ATmega32U4 template (cores/sim_megaxu4.h, GPL-3.0): same USB block, with the
 * AT90USB's own ports (A-F), three 16/8 bit timers with their real pins, 8 ADC inputs and USB memory.
 * Register addresses and vectors come from avr-libc's iousbxx6_7.h. Not modelled: USB host mode, XRAM. */
#include "sim_avr.h"
#define SIM_MMCU "at90usb1286"
#define SIM_CORENAME mcu_usb1286
#define _AVR_IO_H_
#define __ASSEMBLER__
#define __AVR_AT90USB1286__
#include "avr/iousb1286.h"
#ifndef USBRF
#define USBRF 5
#endif
#include "sim_core_declare.h"
#include "avr_eeprom.h"
#include "avr_flash.h"
#include "avr_watchdog.h"
#include "avr_extint.h"
#include "avr_ioport.h"
#include "avr_uart.h"
#include "avr_adc.h"
#include "avr_timer.h"
#include "avr_spi.h"
#include "avr_twi.h"
#include "avr_usb.h"
static void u1286_init(struct avr_t *avr); static void u1286_reset(struct avr_t *avr) {}
#define CMP(t, l, reg, regh, cp, cb, port, pin) [AVR_TIMER_COMP##l] = { .r_ocr = reg, .r_ocrh = regh, .com = AVR_IO_REGBITS(TCCR##t##A, cb, 0x3), .com_pin = AVR_IO_REGBIT(port, pin), .interrupt = { .enable = AVR_IO_REGBIT(TIMSK##t, OCIE##t##l), .raised = AVR_IO_REGBIT(TIFR##t, OCF##t##l), .vector = TIMER##t##_COMP##l##_vect } }
static const struct mcu_t {
  avr_t core; avr_ioport_t porta, portb, portc, portd, porte, portf; avr_eeprom_t eeprom; avr_flash_t selfprog; avr_watchdog_t watchdog; avr_extint_t extint; avr_uart_t uart1; avr_adc_t adc; avr_timer_t timer0, timer1, timer2, timer3; avr_spi_t spi; avr_twi_t twi; avr_usb_t usb;
} mcu_usb1286 = {
  .core = { .mmcu = SIM_MMCU, DEFAULT_CORE(4), .boot_min_words = 512, .boot_fuse = AVR_FUSE_HIGH, .init = u1286_init, .reset = u1286_reset, .rampz = RAMPZ },
  AVR_IOPORT_DECLARE(a, 'A', A),
  .portb = { .name = 'B', .r_port = PORTB, .r_ddr = DDRB, .r_pin = PINB, .pcint = { .enable = AVR_IO_REGBIT(PCICR, PCIE0), .raised = AVR_IO_REGBIT(PCIFR, PCIF0), .vector = PCINT0_vect }, .r_pcint = PCMSK0 },
  AVR_IOPORT_DECLARE(c, 'C', C), AVR_IOPORT_DECLARE(d, 'D', D), AVR_IOPORT_DECLARE(e, 'E', E), AVR_IOPORT_DECLARE(f, 'F', F),
  AVR_EEPROM_DECLARE(EE_READY_vect), AVR_SELFPROG_DECLARE(SPMCSR, SPMEN, SPM_READY_vect), AVR_WATCHDOG_DECLARE(WDTCSR, WDT_vect),
  .extint = { AVR_EXTINT_MEGA_DECLARE(0, 'D', 0, A), AVR_EXTINT_MEGA_DECLARE(1, 'D', 1, A), AVR_EXTINT_MEGA_DECLARE(2, 'D', 2, A), AVR_EXTINT_MEGA_DECLARE(3, 'D', 3, A), AVR_EXTINT_MEGA_DECLARE(4, 'E', 4, B), AVR_EXTINT_MEGA_DECLARE(5, 'E', 5, B), AVR_EXTINT_MEGA_DECLARE(6, 'E', 6, B), AVR_EXTINT_MEGA_DECLARE(7, 'E', 7, B) },
  AVR_UARTX_DECLARE(1, PRR1, PRUSART1),
  .adc = { .r_admux = ADMUX, .mux = { AVR_IO_REGBIT(ADMUX, MUX0), AVR_IO_REGBIT(ADMUX, MUX1), AVR_IO_REGBIT(ADMUX, MUX2), AVR_IO_REGBIT(ADMUX, MUX3), AVR_IO_REGBIT(ADMUX, MUX4) }, .ref = { AVR_IO_REGBIT(ADMUX, REFS0), AVR_IO_REGBIT(ADMUX, REFS1) }, .ref_values = { [0] = ADC_VREF_AREF, [1] = ADC_VREF_AVCC, [3] = ADC_VREF_V256 },
    .adlar = AVR_IO_REGBIT(ADMUX, ADLAR), .r_adcsra = ADCSRA, .aden = AVR_IO_REGBIT(ADCSRA, ADEN), .adsc = AVR_IO_REGBIT(ADCSRA, ADSC), .adate = AVR_IO_REGBIT(ADCSRA, ADATE), .adps = { AVR_IO_REGBIT(ADCSRA, ADPS0), AVR_IO_REGBIT(ADCSRA, ADPS1), AVR_IO_REGBIT(ADCSRA, ADPS2) }, .r_adch = ADCH, .r_adcl = ADCL,
    .r_adcsrb = ADCSRB, .adts = { AVR_IO_REGBIT(ADCSRB, ADTS0), AVR_IO_REGBIT(ADCSRB, ADTS1), AVR_IO_REGBIT(ADCSRB, ADTS2) }, .adts_op = { [0] = avr_adts_free_running },
    .muxmode = { [0] = AVR_ADC_SINGLE(0), [1] = AVR_ADC_SINGLE(1), [2] = AVR_ADC_SINGLE(2), [3] = AVR_ADC_SINGLE(3), [4] = AVR_ADC_SINGLE(4), [5] = AVR_ADC_SINGLE(5), [6] = AVR_ADC_SINGLE(6), [7] = AVR_ADC_SINGLE(7), [30] = AVR_ADC_REF(1100), [31] = AVR_ADC_REF(0) },
    .adc = { .enable = AVR_IO_REGBIT(ADCSRA, ADIE), .raised = AVR_IO_REGBIT(ADCSRA, ADIF), .vector = ADC_vect } },
  .timer0 = { .name = '0', .disabled = AVR_IO_REGBIT(PRR0, PRTIM0), .wgm = { AVR_IO_REGBIT(TCCR0A, WGM00), AVR_IO_REGBIT(TCCR0A, WGM01), AVR_IO_REGBIT(TCCR0B, WGM02) }, WGM_OPS_8, .cs = { AVR_IO_REGBIT(TCCR0B, CS00), AVR_IO_REGBIT(TCCR0B, CS01), AVR_IO_REGBIT(TCCR0B, CS02) }, .cs_div = { 0, 0, 3, 6, 8, 10 }, .r_tcnt = TCNT0,
    .overflow = { .enable = AVR_IO_REGBIT(TIMSK0, TOIE0), .raised = AVR_IO_REGBIT(TIFR0, TOV0), .vector = TIMER0_OVF_vect }, .comp = { CMP(0, A, OCR0A, 0, 0, COM0A0, PORTB, 7), CMP(0, B, OCR0B, 0, 0, COM0B0, PORTD, 0) } },
  .timer1 = { .name = '1', .disabled = AVR_IO_REGBIT(PRR0, PRTIM1), .wgm = { AVR_IO_REGBIT(TCCR1A, WGM10), AVR_IO_REGBIT(TCCR1A, WGM11), AVR_IO_REGBIT(TCCR1B, WGM12), AVR_IO_REGBIT(TCCR1B, WGM13) }, WGM_OPS_16, .cs = { AVR_IO_REGBIT(TCCR1B, CS10), AVR_IO_REGBIT(TCCR1B, CS11), AVR_IO_REGBIT(TCCR1B, CS12) }, .cs_div = { 0, 0, 3, 6, 8, 10 },
    .r_tcnt = TCNT1L, .r_tcnth = TCNT1H, .r_icr = ICR1L, .r_icrh = ICR1H, .ices = AVR_IO_REGBIT(TCCR1B, ICES1), .icp = AVR_IO_REGBIT(PORTD, 4), .overflow = { .enable = AVR_IO_REGBIT(TIMSK1, TOIE1), .raised = AVR_IO_REGBIT(TIFR1, TOV1), .vector = TIMER1_OVF_vect }, .icr = { .enable = AVR_IO_REGBIT(TIMSK1, ICIE1), .raised = AVR_IO_REGBIT(TIFR1, ICF1), .vector = TIMER1_CAPT_vect },
    .comp = { CMP(1, A, OCR1AL, OCR1AH, 0, COM1A0, PORTB, 5), CMP(1, B, OCR1BL, OCR1BH, 0, COM1B0, PORTB, 6), CMP(1, C, OCR1CL, OCR1CH, 0, COM1C0, PORTB, 7) } },
  .timer2 = { .name = '2', .disabled = AVR_IO_REGBIT(PRR0, PRTIM2), .wgm = { AVR_IO_REGBIT(TCCR2A, WGM20), AVR_IO_REGBIT(TCCR2A, WGM21), AVR_IO_REGBIT(TCCR2B, WGM22) }, WGM_OPS_8, .cs = { AVR_IO_REGBIT(TCCR2B, CS20), AVR_IO_REGBIT(TCCR2B, CS21), AVR_IO_REGBIT(TCCR2B, CS22) }, .cs_div = { 0, 0, 3, 5, 6, 7, 8, 10 }, .r_tcnt = TCNT2,
    .overflow = { .enable = AVR_IO_REGBIT(TIMSK2, TOIE2), .raised = AVR_IO_REGBIT(TIFR2, TOV2), .vector = TIMER2_OVF_vect }, .comp = { CMP(2, A, OCR2A, 0, 0, COM2A0, PORTB, 4), CMP(2, B, OCR2B, 0, 0, COM2B0, PORTD, 1) } },
  .timer3 = { .name = '3', .disabled = AVR_IO_REGBIT(PRR1, PRTIM3), .wgm = { AVR_IO_REGBIT(TCCR3A, WGM30), AVR_IO_REGBIT(TCCR3A, WGM31), AVR_IO_REGBIT(TCCR3B, WGM32), AVR_IO_REGBIT(TCCR3B, WGM33) }, WGM_OPS_16, .cs = { AVR_IO_REGBIT(TCCR3B, CS30), AVR_IO_REGBIT(TCCR3B, CS31), AVR_IO_REGBIT(TCCR3B, CS32) }, .cs_div = { 0, 0, 3, 6, 8, 10 },
    .r_tcnt = TCNT3L, .r_tcnth = TCNT3H, .r_icr = ICR3L, .r_icrh = ICR3H, .ices = AVR_IO_REGBIT(TCCR3B, ICES3), .icp = AVR_IO_REGBIT(PORTC, 7), .overflow = { .enable = AVR_IO_REGBIT(TIMSK3, TOIE3), .raised = AVR_IO_REGBIT(TIFR3, TOV3), .vector = TIMER3_OVF_vect }, .icr = { .enable = AVR_IO_REGBIT(TIMSK3, ICIE3), .raised = AVR_IO_REGBIT(TIFR3, ICF3), .vector = TIMER3_CAPT_vect },
    .comp = { CMP(3, A, OCR3AL, OCR3AH, 0, COM3A0, PORTC, 6), CMP(3, B, OCR3BL, OCR3BH, 0, COM3B0, PORTC, 5), CMP(3, C, OCR3CL, OCR3CH, 0, COM3C0, PORTC, 4) } },
  AVR_SPI_DECLARE(PRR0, PRSPI),
  .twi = { .r_twcr = TWCR, .r_twsr = TWSR, .r_twbr = TWBR, .r_twdr = TWDR, .r_twar = TWAR, .r_twamr = TWAMR, .twen = AVR_IO_REGBIT(TWCR, TWEN), .twea = AVR_IO_REGBIT(TWCR, TWEA), .twsta = AVR_IO_REGBIT(TWCR, TWSTA), .twsto = AVR_IO_REGBIT(TWCR, TWSTO), .twwc = AVR_IO_REGBIT(TWCR, TWWC), .twsr = AVR_IO_REGBITS(TWSR, TWS3, 0x1f), .twps = AVR_IO_REGBITS(TWSR, TWPS0, 0x3), .twi = { .enable = AVR_IO_REGBIT(TWCR, TWIE), .raised = AVR_IO_REGBIT(TWCR, TWINT), .raise_sticky = 1, .vector = TWI_vect } },
  /* datasheet 7593: endpoint 0 64 bytes, 1 up to 256, 2-6 up to 64, 832 bytes together */
  .usb = { .name = '1', .disabled = AVR_IO_REGBIT(PRR1, PRUSB), .usbrf = AVR_IO_REGBIT(MCUSR, USBRF), .r_usbcon = USBCON, .r_pllcsr = PLLCSR, .usb_com_vect = USB_COM_vect, .usb_gen_vect = USB_GEN_vect, .ep_count = 7, .dpram_size = 832, .ep_size_max = { 64, 256, 64, 64, 64, 64, 64 }, .ep_banks_max = { 1, 2, 2, 2, 2, 2, 2 },
    .vbus = AVR_IO_REGBIT(USBSTA, VBUS), .id = AVR_IO_REGBIT(USBSTA, 1), .vbusti = AVR_IO_REGBIT(USBINT, VBUSTI), .vbuste = AVR_IO_REGBIT(USBCON, VBUSTE), .otgpade = AVR_IO_REGBIT(USBCON, OTGPADE) },
};
static avr_t *make() { return avr_core_allocate(&mcu_usb1286.core, sizeof(struct mcu_t)); }
avr_kind_t usb1286 = { .names = { "at90usb1286", "at90usb1287" }, .make = make };
static void u1286_init(struct avr_t *avr) {
  struct mcu_t *m = (struct mcu_t *)avr;
  avr_eeprom_init(avr, &m->eeprom); avr_flash_init(avr, &m->selfprog); avr_watchdog_init(avr, &m->watchdog); avr_extint_init(avr, &m->extint);
  avr_ioport_init(avr, &m->porta); avr_ioport_init(avr, &m->portb); avr_ioport_init(avr, &m->portc); avr_ioport_init(avr, &m->portd); avr_ioport_init(avr, &m->porte); avr_ioport_init(avr, &m->portf);
  avr_uart_init(avr, &m->uart1); avr_adc_init(avr, &m->adc); avr_timer_init(avr, &m->timer0); avr_timer_init(avr, &m->timer1); avr_timer_init(avr, &m->timer2); avr_timer_init(avr, &m->timer3); avr_spi_init(avr, &m->spi); avr_twi_init(avr, &m->twi); avr_usb_init(avr, &m->usb);
}
