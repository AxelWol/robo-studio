; Braccio servo firmware, ATmega2560 @16 MHz. UART 38400 8N1. Timer3 = 0.5 us time base.
; Host packet: A5, power, 6 x u16 target (0.5 us ticks, little endian), xor.  power: 0 off, 1 soft, 2 full, 3 freeze
; Reply:       5A, power + 0x30, 6 x u16 current, xor.  0x10: 24 ticks/20 ms and 9600 baud, 0x20: 64 ticks/20 ms and 38400 baud.
; Boots with servo power off. Joint limits and a speed cap of 64 ticks/20 ms (about 155 deg/s) are enforced here.
; SRAM: 0x200 current, 0x20C target, 0x220 packet, 0x230 reply. r1=0 r3=reply bytes left r4:7=pulse start, width r20=rx index r21=power r22:23=frame start
 cli
 ldi r16,0x21
 out 0x3E,r16
 ldi r16,0xFF
 out 0x3D,r16
 clr r1
 cbi 0x05,6
 ldi r16,0x70
 out 0x04,r16
 ldi r16,0x28
 out 0x0D,r16
 ldi r16,0x48
 sts 0x101,r16
 ldi r16,0x02
 sts 0xC0,r16
 sts 0xC5,r1
 ldi r16,51
 sts 0xC4,r16
 ldi r16,0x06
 sts 0xC2,r16
 ldi r16,0x18
 sts 0xC1,r16
 sts 0x90,r1
 ldi r16,0x02
 sts 0x91,r16
 ldi r16,0x04
 sts 0x87,r16
 ldi r16,0x23
 sts 0x86,r16
 sts 0x8B,r1
 ldi r16,160
 sts 0x8A,r16
 ldi r16,0x02
 sts 0x80,r16
 ldi r16,0x1A
 sts 0x81,r16
 ldi r26,0x00
 ldi r27,0x02
 ldi r24,0x80
 ldi r25,0x0B
 ldi r17,12
init:
 st X+,r24
 st X+,r25
 dec r17
 brne init
 ldi r24,0xE0
 ldi r25,0x07
 sts 0x20A,r24
 sts 0x20B,r25
 sts 0x216,r24
 sts 0x217,r25
 clr r3
 clr r20
 clr r21
frame:
 lds r22,0x94
 lds r23,0x95
%PULSES%
 ldi r28,0x00
 ldi r29,0x02
 ldi r19,6
ramp:
 ldd r24,0
 ldd r25,1
 ldd r26,12
 ldd r27,13
 tst r21
 breq copy
 sub r26,r24
 sbc r27,r25
 brmi neg
 cpi r26,65
 cpc r27,r1
 brlo addit
 ldi r26,64
 ldi r27,0
 rjmp addit
neg:
 cpi r26,0xC0
 ldi r18,0xFF
 cpc r27,r18
 brge addit
 ldi r26,0xC0
 ldi r27,0xFF
addit:
 add r24,r26
 adc r25,r27
 rjmp store
copy:
 movw r24,r26
store:
 std 0,r24
 std 1,r25
 adiw r28,2
 dec r19
 brne ramp
rest:
 rcall rxpoll
 lds r16,0x94
 lds r17,0x95
 sub r16,r22
 sbc r17,r23
 cpi r16,0x40
 ldi r18,0x9C
 cpc r17,r18
 brlo rest
 rjmp frame
rxpoll:
 rcall txpoll
 lds r16,0xC0
 sbrs r16,7
 ret
 lds r17,0xC6
 tst r20
 brne have
 cpi r17,0xA5
 breq have
 ret
have:
 ldi r26,0x20
 ldi r27,0x02
 add r26,r20
 st X,r17
 inc r20
 cpi r20,15
 breq packet
 rjmp rxpoll
packet:
 clr r20
 ldi r26,0x20
 clr r16
 ldi r18,15
sum:
 ld r17,X+
 eor r16,r17
 dec r18
 brne sum
 tst r16
 brne bad
 lds r17,0x221
 cpi r17,4
 brsh bad
 cpi r17,3
 breq freeze
; After a reset the pose is unknown: refuse full power until a soft start, and just report the state.
 cpi r17,2
 brne pok
 tst r21
 brne pok
 rjmp status
pok:
 ldi r28,0x22
 ldi r29,0x02
 ldi r26,0x0C
 ldi r27,0x02
 ldi r30,lo(limits)
 ldi r31,hi(limits)
 ldi r19,6
clamp:
 ld r24,Y+
 ld r25,Y+
 lpm r16,Z+
 lpm r18,Z+
 cp r24,r16
 cpc r25,r18
 brsh c1
 mov r24,r16
 mov r25,r18
c1:
 lpm r16,Z+
 lpm r18,Z+
 cp r16,r24
 cpc r18,r25
 brsh c2
 mov r24,r16
 mov r25,r18
c2:
 st X+,r24
 st X+,r25
 dec r19
 brne clamp
 mov r21,r17
 cpi r17,0
 breq poff
 cpi r17,1
 breq psoft
 ldi r16,0x04
 sts 0x8B,r16
 ldi r16,0x23
 sts 0x8A,r16
 rjmp pon
psoft:
 sts 0x8B,r1
 ldi r16,160
 sts 0x8A,r16
pon:
 ldi r16,0x22
 sts 0x80,r16
 rjmp status
poff:
 ldi r16,0x02
 sts 0x80,r16
 rjmp status
bad:
 ret
freeze:
 ldi r28,0x00
 ldi r29,0x02
 ldi r19,12
fz:
 ldd r16,0
 std 12,r16
 adiw r28,1
 dec r19
 brne fz
status:
; The reply is buffered and sent one byte per poll, so that it never holds up the 20 ms servo frame.
 ldi r26,0x30
 ldi r27,0x02
 ldi r19,0x5A
 st X+,r19
 mov r17,r21
 ori r17,0x30
 eor r19,r17
 st X+,r17
 ldi r28,0x00
 ldi r29,0x02
 ldi r18,12
sl:
 ld r17,Y+
 eor r19,r17
 st X+,r17
 dec r18
 brne sl
 st X+,r19
 ldi r16,15
 mov r3,r16
 ret
txpoll:
 tst r3
 breq txend
 lds r16,0xC0
 sbrs r16,5
 ret
 ldi r26,0x3F
 ldi r27,0x02
 sub r26,r3
 ld r17,X+
 sts 0xC6,r17
 dec r3
txend:
 ret
limits:
 .dw 1088
 .dw 4800
 .dw 1397
 .dw 4491
 .dw 1088
 .dw 4800
 .dw 1088
 .dw 4800
 .dw 1088
 .dw 4800
 .dw 1294
 .dw 2593
