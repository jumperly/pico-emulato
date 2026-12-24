/* Runs on QEMU's mps2-an505 (Cortex-M33): executes the records of tests.bin one by one and writes
 * the state after each into ref.bin. See README.md. */
typedef unsigned int u32;
struct rec { u32 op[2]; u32 info; u32 pad; u32 s[32]; u32 apsr, fpscr; u32 r[13]; u32 pad2; u32 mem[64]; };
struct out { u32 status; u32 s[32]; u32 apsr, fpscr; u32 r[13]; u32 mem[64]; };
static struct rec in; static struct out res;
u32 saved_sp; extern u32 slot[]; void run(u32 *ctx, struct out *o); extern void recover(void);
static u32 mem[64] __attribute__((aligned(16)));

static u32 semi(u32 op, void *arg) {
  register u32 r0 __asm("r0") = op; register void *r1 __asm("r1") = arg;
  __asm volatile("bkpt 0xAB" : "+r"(r0) : "r"(r1) : "memory", "cc"); return r0;
}
static u32 opened(const char *name, u32 mode) { u32 n = 0; while (name[n]) n++; u32 a[3] = {(u32)name, mode, n}; return semi(1, a); }

void __attribute__((naked)) fault(void) {
  __asm volatile(
    "ldr r0, =recover\n bic r0, r0, #1\n str r0, [sp, #24]\n"
    "mov r0, #0x01000000\n str r0, [sp, #28]\n"
    "ldr r0, =0xE000ED28\n ldr r1, [r0]\n str r1, [r0]\n ldr r1, [r0, #4]\n str r1, [r0, #4]\n bx lr\n");
}

void main(void) {
  *(volatile u32 *)0xE000ED88 |= 0xF << 20; __asm volatile("dsb\nisb");
  *(volatile u32 *)0xE000EF34 &= ~(3u << 30); __asm volatile("dsb\nisb");  /* no lazy stacking */
  u32 f = opened("tests.bin", 1), g = opened("ref.bin", 5), n = 0;
  for (;;) {
    u32 a[3] = {f, (u32)&in, sizeof in};
    if (semi(6, a) != 0) break;
    u32 base = in.info & 15; u32 at = (u32)&mem[32];
    for (int i = 0; i < 64; i++) mem[i] = in.mem[i];
    if (base < 13) in.r[base] += at;
    slot[0] = in.op[0]; slot[1] = in.op[1]; __asm volatile("dsb\nisb");
    res.status = 0;
    run(in.s, &res);
    if (base < 13) res.r[base] -= at;
    for (int i = 0; i < 64; i++) res.mem[i] = mem[i];
    u32 b[3] = {g, (u32)&res, sizeof res};
    semi(5, b); n++;
  }
  semi(2, &g);
  u32 e[2] = {0x20026, 0}; semi(0x18, (void *)e[0]);
  for (;;) ;
}
extern u32 _stack;
__attribute__((section(".vec"), used)) static void *const vec[16] = { &_stack, (void *)main, (void *)fault, (void *)fault, (void *)fault, (void *)fault, (void *)fault, (void *)fault };
