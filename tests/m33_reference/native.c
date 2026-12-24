/* The records of tests.bin on the core of this emulator. usage: native tests.bin ours.bin */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "emulator.h"
#include "nvic.h"
#include "gpio.h"
typedef uint32_t u32;
struct rec { u32 op[2]; u32 info; u32 pad; u32 s[32]; u32 apsr, fpscr; u32 r[13]; u32 pad2; u32 mem[64]; };
struct out { u32 status; u32 s[32]; u32 apsr, fpscr; u32 r[13]; u32 mem[64]; };
extern int num_active_cores;
int main(int argc, char **argv) {
  FILE *f = fopen(argv[1], "rb"), *g = fopen(argv[2], "wb");
  static struct rec in; static struct out o;
  cpu_init(); dual_core_init();
  membus_rp2350_mode = 1; membus_rp2350_arm = 1;
  num_active_cores = 1; set_active_core(0);
  mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
  nvic_reset(); gpio_init();
  const u32 code = RAM_BASE + 0x1000, at = RAM_BASE + 0x3000;
  long n = 0;
  while (fread(&in, sizeof in, 1, f) == 1) {
    u32 base = in.info & 15, steps = (in.info >> 8) & 15, bytes = (in.info >> 12) & 15;
    for (int i = 0; i < 64; i++) mem_write32(at - 128 + 4 * i, in.mem[i]);
    if (base < 13) in.r[base] += at;
    mem_write32(code, in.op[0]); mem_write32(code + 4, in.op[1]);
    for (int i = 0; i < 13; i++) cpu.r[i] = in.r[i];
    cpu.r[13] = RAM_BASE + 0x8000; cpu.r[14] = 0xFFFFFFFF; cpu.r[15] = code;
    memcpy(cpu.vfp_s, in.s, sizeof in.s);
    cpu.vfp_fpscr = in.fpscr; cpu.xpsr = 0x01000000u | in.apsr; cpu.primask = 0; cpu.faultmask = 0; cpu.control = CONTROL_FPCA;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.it_len = 0; cpu.it_pos = 0;
    memset(&o, 0, sizeof o);
    for (u32 i = 0; i < steps; i++) cpu_step();
    if (cpu.r[15] != code + bytes) o.status = 1;
    memcpy(o.s, cpu.vfp_s, sizeof o.s);
    o.apsr = cpu.xpsr; o.fpscr = cpu.vfp_fpscr;
    for (int i = 0; i < 13; i++) o.r[i] = cpu.r[i];
    if (base < 13) o.r[base] -= at;
    for (int i = 0; i < 64; i++) o.mem[i] = mem_read32(at - 128 + 4 * i);
    if (o.status) { nvic_reset(); dual_core_init(); set_active_core(0); }
    fwrite(&o, sizeof o, 1, g); n++;
  }
  fprintf(stderr, "%ld records\n", n);
  return 0;
}
