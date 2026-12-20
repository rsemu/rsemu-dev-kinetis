.syntax unified
.cpu cortex-m4
.thumb
.fpu fpv4-sp-d16
@ Enable LPUART0 and PORTA in SIM_SCGC2/5 and select a module clock.
movw r0,#0
movt r0,#0x4004
movw r1,#0x802c
adds r0,r0,r1
movs r1,#16
str r1,[r0]
movs r1,#1
lsls r1,r1,#26
str.w r1,[r0,#-40]
movs r1,#1
lsls r1,r1,#9
str r1,[r0,#12]
@ PTA3 output high, record PDIR in SRAM.
movw r0,#0x9000
movt r0,#0x4004
movw r1,#0x100
str r1,[r0,#12]
movw r0,#0xf000
movt r0,#0x400f
movs r1,#8
str r1,[r0,#20]
str r1,[r0,#4]
ldr r1,[r0,#16]
mov.w r2,#0x20000000
str r1,[r2]
@ Enable CP10/CP11, then verify FPv4-SP-D16 on a real VADD.F32.
movw r0,#0xed88
movt r0,#0xe000
mov.w r1,#0x00f00000
str r1,[r0]
dsb
isb
vmov.f32 s0,#1.5
vadd.f32 s1,s0,s0
vstr s1,[r2,#8]
@ LPUART0 RX and TX, then send K.
movw r0,#0x4000
movt r0,#0x400c
movs r1,#3
lsls r1,r1,#18
str r1,[r0,#8]
movs r1,#75
strb r1,[r0,#12]
@ Enable IRQ30 and receive interrupts. Wait on the UART.
movw r3,#0xe100
movt r3,#0xe000
mov.w r1,#0x40000000
str r1,[r3]
movs r1,#11
lsls r1,r1,#18
str r1,[r0,#8]
idle:
wfi
b idle
@ Handler at flash address 0x300.
.org 0x100
ldr r1,[r0,#12]
str r1,[r2,#4]
bx lr
