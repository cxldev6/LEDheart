; =====================================================================
;  ATtiny24A + SN74HC595N (8 LEDs) + Taster
;
;  PB0 (Pin2)  -> SER    (595 Pin14)
;  PB1 (Pin3)  -> SRCLK  (595 Pin11)
;  PB2 (Pin5)  -> RCLK   (595 Pin12)
;  PA3 (Pin10) -> /OE    (595 Pin13)  statisch low
;  PA0 (Pin13) <- Taster gegen GND (interner Pull-up)
;
;  LED_INVERT=1 : Output LOW = LED an   (deine Verdrahtung)
;  LED_INVERT=0 : Output HIGH = LED an
;  BTNTEST=1    : alle LEDs AN = Taster gedrueckt erkannt
;
;  Klick       : Modus 1 -> 2 -> 3 -> 1
;  >=2s halten : sofort dunkelste Stufe, dann alle 1.6s eine Stufe hoch
;                bis Stufe 4, dort bleiben. Loslassen = Stufe bleibt.
; =====================================================================

.equ LED_INVERT, 1
.equ BTNTEST,    0

; ---------- ATtiny24A I/O-Register ----------
.equ PINA,    0x19
.equ DDRA,    0x1A
.equ PORTA,   0x1B
.equ PINB,    0x16
.equ DDRB,    0x17
.equ PORTB,   0x18
.equ WDTCSR,  0x21
.equ CLKPR,   0x26
.equ TCCR0A,  0x30
.equ TCNT0,   0x32
.equ TCCR0B,  0x33
.equ MCUSR,   0x34
.equ OCR0A,   0x36
.equ TIMSK0,  0x39
.equ SPL,     0x3D
.equ SREG,    0x3F
.equ RAMEND,  0x00DF

; ---------- Bits ----------
.equ WDE,     3
.equ WDCE,    4
.equ CLKPCE,  7
.equ WGM01,   1
.equ CS01,    1
.equ OCIE0A,  1

; ---------- Pins ----------
.equ SER,     0
.equ SRCLK,   1
.equ RCLK,    2
.equ OE_N,    3
.equ BTN,     0

; ---------- Timing ----------
.equ SLOTS,    32
.equ FRAME_HZ, 250
.equ BTN_DIV,  10               ; 25 Hz -> 40 ms Ticks
.equ HOLD_T,   50               ; 2 s
.equ DIM_T,    40               ; 1.6 s pro Stufe
.equ LOCK_T,   1                ; 40 ms Prellsperre
.equ HOLD_MAX, 255              ; ~10 s Klemmschutz
.equ CHASE_F,  28               ; 112 ms pro Schritt (~0.9 s/Umlauf)

; =====================================================================
.section .bss
var_start:
pwm_lvl:    .space 8
led_cur:    .space 8
led_tgt:    .space 8
led_spd:    .space 8
led_err:    .space 8
pwm_slot:   .space 1
frame_cnt:  .space 1
anim_mode:  .space 1
brt_lvl:    .space 1
brt_cur:    .space 1
up_shift:   .space 1
btn_state:  .space 1
btn_lock:   .space 1
hold:       .space 1
btn_div:    .space 1
dim_flag:   .space 1
dim_cnt:    .space 1
chase_cnt:  .space 1
chase_head: .space 1
rng_lo:     .space 1
rng_hi:     .space 1
var_end:

; =====================================================================
.section .text
.global _start
_start:
    rjmp    init                ; 0x0000 RESET
    reti                        ; INT0
    reti                        ; PCINT0
    reti                        ; PCINT1
    reti                        ; WDT
    reti                        ; TIM1_CAPT
    reti                        ; TIM1_COMPA
    reti                        ; TIM1_COMPB
    reti                        ; TIM1_OVF
    rjmp    isr_pwm             ; 0x0009 TIM0_COMPA
    reti                        ; TIM0_COMPB
    reti                        ; TIM0_OVF
    reti                        ; ANA_COMP
    reti                        ; ADC
    reti                        ; EE_RDY
    reti                        ; USI_START
    reti                        ; USI_OVF

; =====================================================================
init:
    ldi     r16, lo8(RAMEND)
    out     SPL, r16

    clr     r17
    out     MCUSR, r17
    ldi     r16, (1<<WDCE)|(1<<WDE)
    out     WDTCSR, r16
    out     WDTCSR, r17

    ldi     r16, (1<<CLKPCE)            ; 8 MHz
    out     CLKPR, r16
    out     CLKPR, r17

    ldi     r16, (1<<SER)|(1<<SRCLK)|(1<<RCLK)
    out     DDRB, r16
    out     PORTB, r17
    ldi     r16, (1<<OE_N)
    out     DDRA, r16
    ldi     r16, 0xFF
    out     PORTA, r16                  ; Pull-ups, /OE=1

    ldi     r30, lo8(var_start)         ; Variablen = 0
    ldi     r31, hi8(var_start)
    ldi     r16, (var_end - var_start)
1:  st      Z+, r17
    dec     r16
    brne    1b

    ldi     r16, 3                      ; Start: Stufe 4
    sts     brt_lvl, r16
    ldi     r16, 0xA5
    sts     rng_lo, r16
    ldi     r16, 0x5C
    sts     rng_hi, r16

    ; --- Dither-Phasen versetzt (nur fuer Lauflicht/Funkeln relevant) ---
    ldi     r30, lo8(led_err)
    ldi     r31, hi8(led_err)
    clr     r16
    ldi     r18, 8
3:  st      Z+, r16
    inc     r16
    dec     r18
    brne    3b

.if LED_INVERT
    sbi     PORTB, SER                  ; Ruhepegel = LEDs aus
.else
    cbi     PORTB, SER
.endif
    ldi     r16, 8
2:  sbi     PORTB, SRCLK
    cbi     PORTB, SRCLK
    dec     r16
    brne    2b
    sbi     PORTB, RCLK
    cbi     PORTB, RCLK
    cbi     PORTA, OE_N

    ldi     r16, (1<<WGM01)
    out     TCCR0A, r16
    ldi     r16, 124                    ; 8 kHz
    out     OCR0A, r16
    out     TCNT0, r17
    ldi     r16, (1<<CS01)
    out     TCCR0B, r16
    ldi     r16, (1<<OCIE0A)
    out     TIMSK0, r16
    sei

; =====================================================================
main_loop:
    rcall   wait_frame
.if BTNTEST
    rcall   anim_btntest
.else
    rcall   button_task
    rcall   master_task
    lds     r16, anim_mode
    cpi     r16, 1
    breq    ml_twinkle
    cpi     r16, 2
    breq    ml_chase
    rcall   anim_static
    rjmp    ml_render
ml_twinkle:
    rcall   anim_twinkle
    rjmp    ml_render
ml_chase:
    rcall   anim_chase
.endif
ml_render:
    rcall   render_fade
    rcall   render_pwm
    rjmp    main_loop

wait_frame:
    lds     r16, frame_cnt
    tst     r16
    breq    wait_frame
    cli
    lds     r16, frame_cnt
    dec     r16
    sts     frame_cnt, r16
    sei
    ret

; =====================================================================
isr_pwm:
    push    r16
    in      r16, SREG
    push    r16
    push    r17
    push    r24
    push    r25
    push    r30
    push    r31

    lds     r24, pwm_slot
    ldi     r30, lo8(pwm_lvl+8)
    ldi     r31, hi8(pwm_lvl+8)
    ldi     r25, 8
    clr     r16
isr_build:
    ld      r17, -Z
    lsl     r16
    cp      r24, r17
    brcc    isr_off
    ori     r16, 1
isr_off:
    dec     r25
    brne    isr_build

.if LED_INVERT
    com     r16                         ; Polaritaet drehen
.endif

    ldi     r25, 8
isr_shift:
    cbi     PORTB, SER
    lsl     r16
    brcc    isr_ser0
    sbi     PORTB, SER
isr_ser0:
    sbi     PORTB, SRCLK
    cbi     PORTB, SRCLK
    dec     r25
    brne    isr_shift
    sbi     PORTB, RCLK
    cbi     PORTB, RCLK

    inc     r24
    cpi     r24, SLOTS
    brlo    isr_store
    clr     r24
    lds     r25, frame_cnt
    inc     r25
    sts     frame_cnt, r25
isr_store:
    sts     pwm_slot, r24

    pop     r31
    pop     r30
    pop     r25
    pop     r24
    pop     r17
    pop     r16
    out     SREG, r16
    pop     r16
    reti

; =====================================================================
button_task:
    lds     r16, btn_div
    inc     r16
    cpi     r16, BTN_DIV
    brlo    bd_out
    clr     r16
    sts     btn_div, r16
    rjmp    bt_run
bd_out:
    sts     btn_div, r16
    ret

bt_run:
    lds     r18, btn_lock
    tst     r18
    breq    bt_sample
    dec     r18
    sts     btn_lock, r18
    rjmp    bt_hold

bt_sample:
    in      r16, PINA
    andi    r16, (1<<BTN)
    ldi     r17, (1<<BTN)
    eor     r16, r17                    ; 1 = gedrueckt
    lds     r17, btn_state
    cp      r16, r17
    breq    bt_hold
    sts     btn_state, r16
    ldi     r18, LOCK_T
    sts     btn_lock, r18
    tst     r16
    brne    bt_press

bt_release:
    clr     r16
    sts     hold, r16
    sts     dim_cnt, r16
    lds     r16, dim_flag
    clr     r17
    sts     dim_flag, r17
    tst     r16
    brne    bt_done                     ; Langdruck beendet -> kein Wechsel
    lds     r16, anim_mode
    inc     r16
    cpi     r16, 3
    brlo    bt_mode_ok
    clr     r16
bt_mode_ok:
    sts     anim_mode, r16
    clr     r16
    sts     chase_cnt, r16
    sts     chase_head, r16
bt_done:
    ret

bt_press:
    clr     r16
    sts     hold, r16
    sts     dim_flag, r16
    sts     dim_cnt, r16
    in      r16, TCNT0
    lds     r17, rng_lo
    eor     r16, r17
    brne    bt_seed
    ldi     r16, 0x5A
bt_seed:
    sts     rng_lo, r16
    ret

bt_hold:
    lds     r16, btn_state
    tst     r16
    breq    bt_done
    lds     r16, hold
    cpi     r16, HOLD_MAX
    breq    bt_stuck
    inc     r16
    sts     hold, r16
    cpi     r16, HOLD_T
    brlo    bt_done
    lds     r17, dim_flag
    tst     r17
    brne    bt_dim_run
    ; --- 2 s erreicht: sofort auf die dunkelste Stufe (sichtbar) ---
    ldi     r17, 1
    sts     dim_flag, r17
    clr     r17
    sts     dim_cnt, r17
    clr     r18
    sts     brt_lvl, r18                ; Stufe 1
    ret
bt_dim_run:
    lds     r17, dim_cnt
    inc     r17
    cpi     r17, DIM_T
    brlo    bt_dim_store
    clr     r17
    lds     r18, brt_lvl
    cpi     r18, 3
    brsh    bt_dim_store                ; bei Stufe 4 bleiben, nicht wrappen
    inc     r18
    sts     brt_lvl, r18
bt_dim_store:
    sts     dim_cnt, r17
    ret
bt_stuck:
    clr     r16
    sts     dim_flag, r16
    ret

; =====================================================================
master_task:
    lds     r30, brt_lvl
    clr     r31
    subi    r30, lo8(-(brt_tab))
    sbci    r31, hi8(-(brt_tab))
    lpm     r17, Z
    lds     r16, brt_cur
    ldi     r18, 5                      ; langsamer, weicher
    ldi     r19, 5
    rcall   fade_one
    sts     brt_cur, r16
    ret

; =====================================================================
anim_static:
    ldi     r16, 4
    sts     up_shift, r16
    ldi     r17, 255
    ldi     r30, lo8(led_tgt)
    ldi     r31, hi8(led_tgt)
    ldi     r28, lo8(led_spd)
    ldi     r29, hi8(led_spd)
    ldi     r18, 8
1:  st      Z+, r17
    st      Y+, r16
    dec     r18
    brne    1b
    ret

; =====================================================================
anim_twinkle:
    ldi     r16, 3
    sts     up_shift, r16
    ldi     r30, lo8(led_cur)
    ldi     r31, hi8(led_cur)
    ldi     r28, lo8(led_tgt)
    ldi     r29, hi8(led_tgt)
    ldi     r26, lo8(led_spd)
    ldi     r27, hi8(led_spd)
    ldi     r18, 8
    clr     r23
tw_loop:
    ld      r16, Z+
    ld      r17, Y
    or      r23, r16
    or      r23, r17
    cp      r16, r17
    brne    tw_next
    tst     r17
    breq    tw_idle
    clr     r17
    st      Y, r17
    rjmp    tw_next
tw_idle:
    rcall   rand8
    andi    r24, 0x7F                   ; 1/128
    brne    tw_next
    rcall   rand8
    mov     r17, r24
    lsr     r17
    subi    r17, -96                    ; Peak 96..223
    st      Y, r17
    or      r23, r17
    rcall   rand8
    mov     r17, r24
    andi    r17, 1
    subi    r17, -5
    st      X, r17
tw_next:
    adiw    r28, 1
    adiw    r26, 1
    dec     r18
    brne    tw_loop
    tst     r23
    brne    tw_ret
    rcall   rand8                       ; Notzuendung: nie alles dunkel
    mov     r19, r24
    andi    r19, 7
    ldi     r30, lo8(led_tgt)
    ldi     r31, hi8(led_tgt)
    add     r30, r19
    clr     r24
    adc     r31, r24
    ldi     r17, 200
    st      Z, r17
    ldi     r26, lo8(led_spd)
    ldi     r27, hi8(led_spd)
    add     r26, r19
    clr     r24
    adc     r27, r24
    ldi     r17, 5
    st      X, r17
tw_ret:
    ret

; =====================================================================
anim_chase:
    ldi     r16, 3
    sts     up_shift, r16
    lds     r16, chase_cnt
    inc     r16
    cpi     r16, CHASE_F
    brlo    ch_store
    clr     r16
    lds     r17, chase_head
    inc     r17
    andi    r17, 7
    sts     chase_head, r17
ch_store:
    sts     chase_cnt, r16
    lds     r17, chase_head
    ldi     r18, 255
    ldi     r30, lo8(led_tgt)
    ldi     r31, hi8(led_tgt)
    ldi     r28, lo8(led_spd)
    ldi     r29, hi8(led_spd)
    ldi     r19, 8
    clr     r20
1:  clr     r21
    cp      r20, r17
    brne    2f
    mov     r21, r18
2:  st      Z+, r21
    ldi     r21, 5
    st      Y+, r21
    inc     r20
    dec     r19
    brne    1b
    ret

; =====================================================================
render_fade:
    ldi     r30, lo8(led_cur)
    ldi     r31, hi8(led_cur)
    ldi     r28, lo8(led_tgt)
    ldi     r29, hi8(led_tgt)
    ldi     r26, lo8(led_spd)
    ldi     r27, hi8(led_spd)
    ldi     r25, 8
1:  ld      r16, Z
    ld      r17, Y
    lds     r18, up_shift
    ld      r19, X
    rcall   fade_one
    st      Z+, r16
    adiw    r28, 1
    adiw    r26, 1
    dec     r25
    brne    1b
    ret

fade_one:
    cp      r16, r17
    breq    f_ret
    brlo    f_up
f_dn:
    mov     r20, r16
    sub     r20, r17
    mov     r21, r20
f_dn_sh:
    lsr     r21
    dec     r19
    brne    f_dn_sh
    inc     r21
    cp      r21, r20
    brlo    f_dn_ok
    mov     r21, r20
f_dn_ok:
    sub     r16, r21
    ret
f_up:
    mov     r20, r17
    sub     r20, r16
    mov     r21, r20
f_up_sh:
    lsr     r21
    dec     r18
    brne    f_up_sh
    inc     r21
    cp      r21, r20
    brlo    f_up_ok
    mov     r21, r20
f_up_ok:
    add     r16, r21
f_ret:
    ret

; =====================================================================
;  Helligkeit (alle Modi) + Gamma -> PWM
;  Modus 0 (statisch): KEIN Dithering -> kein Flackern
;  Modus 1/2: Dithering fuer weiche Fades
; =====================================================================
render_pwm:
    ldi     r30, lo8(led_cur)
    ldi     r31, hi8(led_cur)
    ldi     r28, lo8(pwm_lvl)
    ldi     r29, hi8(pwm_lvl)
    ldi     r26, lo8(led_err)
    ldi     r27, hi8(led_err)
    ldi     r25, 8
rp_loop:
    ld      r16, Z+                     ; Envelope
    lds     r17, brt_cur
    rcall   mul_hi                      ; r22 = Envelope*Master/256
    cpi     r22, 254
    brsh    rp_full
    mov     r16, r22
    mov     r17, r22
    rcall   mul_hi                      ; Gamma 2: r22 = eff^2/256
    mov     r24, r22
    lsr     r24
    lsr     r24
    lsr     r24                         ; Basis 0..31
    andi    r22, 7                      ; Bruchteil
    lds     r20, anim_mode
    cpi     r20, 0
    breq    rp_nodith                   ; statisch: kein Dither
    ld      r20, X
    add     r20, r22
    cpi     r20, 8
    brlo    rp_store
    subi    r20, 8
    inc     r24
    rjmp    rp_store
rp_nodith:
    clr     r20                         ; err=0, kein Dither
rp_store:
    st      X+, r20
    st      Y+, r24
    dec     r25
    brne    rp_loop
    ret
rp_full:
    ldi     r24, 32
    st      Y+, r24
    adiw    r26, 1
    dec     r25
    brne    rp_loop
    ret

; r22 = (r16*r17)>>8
mul_hi:
    mov     r20, r16
    clr     r21
    clr     r22
    clr     r23
    ldi     r24, 8
1:  lsr     r17
    brcc    2f
    add     r23, r20
    adc     r22, r21
2:  lsl     r20
    rol     r21
    dec     r24
    brne    1b
    ret

; =====================================================================
rand8:
    lds     r24, rng_lo
    lds     r25, rng_hi
    lsr     r25
    ror     r24
    brcc    1f
    ldi     r20, 0xB4
    eor     r25, r20
1:  sts     rng_lo, r24
    sts     rng_hi, r25
    ret

; =====================================================================
.if BTNTEST
anim_btntest:
    ldi     r16, 255
    sts     brt_cur, r16
    in      r16, PINA
    andi    r16, (1<<BTN)
    ldi     r17, 255
    breq    abt_wr
    ldi     r17, 0
abt_wr:
    ldi     r30, lo8(led_cur)
    ldi     r31, hi8(led_cur)
    ldi     r28, lo8(led_tgt)
    ldi     r29, hi8(led_tgt)
    ldi     r18, 8
1:  st      Z+, r17
    st      Y+, r17
    dec     r18
    brne    1b
    ret
.endif

; =====================================================================
.balign 2
brt_tab:
    .byte   65, 129, 193, 255   ; Stufe 1..4 = 6.25 / 25 / 56 / 100 % Duty
