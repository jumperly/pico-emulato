  .syntax unified
  .thumb
  .section .text
  .global run, slot, recover
  .type run, %function
  .type recover, %function
  .balign 16
run:
  push {r4-r11, lr}
  sub sp, #4
  ldr r2, =saved_sp
  str sp, [r2]
  ldr r2, =outptr
  str r1, [r2]
  mov r12, r0
  vldmia r12!, {s0-s31}
  ldr r1, [r12], #4
  msr APSR_nzcvqg, r1
  ldr r1, [r12], #4
  vmsr fpscr, r1
  ldm r12, {r0-r12}
  b slot
  .balign 8
slot:
  .space 8
  push.w {r0-r12}
  mrs r0, APSR
  vmrs r1, fpscr
  ldr r2, =outptr
  ldr r2, [r2]
  add r2, #4
  vstmia r2!, {s0-s31}
  stmia r2!, {r0, r1}
  mov r3, #13
1: pop {r0}
  stmia r2!, {r0}
  subs r3, #1
  bne 1b
  add sp, #4
  pop {r4-r11, pc}
recover:
  ldr r2, =saved_sp
  ldr sp, [r2]
  ldr r2, =outptr
  ldr r2, [r2]
  mov r0, #1
  str r0, [r2]
  add sp, #4
  pop {r4-r11, pc}
  .ltorg
  .section .bss
  .balign 4
outptr: .space 4
