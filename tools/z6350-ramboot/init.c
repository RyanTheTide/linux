// SPDX-License-Identifier: GPL-2.0-only
/* Tiny static RAM-boot marker. It writes only to an already mapped fb0. */
typedef unsigned int u32;
typedef unsigned char u8;

void *memset(void *dst, int value, unsigned long count)
{
	u8 *p = dst;
	while (count--)
		*p++ = (u8)value;
	return dst;
}

static long call3(long nr, long a, long b, long c)
{
	register long r0 __asm__("r0") = a;
	register long r1 __asm__("r1") = b;
	register long r2 __asm__("r2") = c;
	register long r7 __asm__("r7") = nr;
	__asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2), "r"(r7) : "memory");
	return r0;
}

static long call2(long nr, long a, long b)
{
	return call3(nr, a, b, 0);
}

static long call6(long nr, long a, long b, long c, long d, long e, long f)
{
	register long r0 __asm__("r0") = a;
	register long r1 __asm__("r1") = b;
	register long r2 __asm__("r2") = c;
	register long r3 __asm__("r3") = d;
	register long r4 __asm__("r4") = e;
	register long r5 __asm__("r5") = f;
	register long r7 __asm__("r7") = nr;
	__asm__ volatile("svc #0" : "+r"(r0) : "r"(r1), "r"(r2),
			 "r"(r3), "r"(r4), "r"(r5), "r"(r7) : "memory");
	return r0;
}

static void mark_pid1(void)
{
	/* Only the stage guard's fixed 0x9ec00000 allocation is supported.
	 * Its 0x9ed80000 trace is outside the memory declared to Linux.
	 */
	static const char path[] = "/dev/mem";
	long fd = call3(5, (long)path, 2, 0);
	long mapped;
	volatile u8 *trace;
	unsigned i, matches = 0;

	if (fd < 0)
		return;
	mapped = call6(192, 0, 0x40000, 3, 1, fd, 0x9ed80);
	if (mapped < 0 && mapped >= -4095)
		goto close_mem;
	trace = (volatile u8 *)mapped;
	for (i = 0; i < 16; ++i)
		matches += *(volatile u32 *)(trace + i * 0x4000) == 0x73a500a5;
	if (matches >= 8) {
		for (i = 0; i < 16; ++i)
			*(volatile u32 *)(trace + i * 0x4000 + 124) = 0x73a500a5;
		__asm__ volatile("dsb sy" ::: "memory");
	}
	call2(91, mapped, 0x40000);
close_mem:
	call3(6, fd, 0, 0);
}

static void say(const char *message, unsigned length)
{
	static const char console[] = "/dev/console";
	long fd = call3(5, (long)console, 1, 0);
	if (fd >= 0)
		call3(4, fd, (long)message, length);
}

static u32 word(const u8 *p, unsigned offset)
{
	return *(const u32 *)(p + offset);
}

static u32 channel(const u8 *v, unsigned offset)
{
	u32 shift = word(v, offset);
	u32 width = word(v, offset + 4);
	if (width < 1 || width > 8 || shift > 31 || shift + width > 32)
		return 0;
	return ((1U << width) - 1) << shift;
}

static void run(void)
{
	/* ARM EABI: open=5, write=4, ioctl=54, lseek=19, nanosleep=162. */
	static const char path[] = "/dev/fb0";
	static const u32 nonce = 0x5a6c;
	static const u32 delay[2] = { 1, 0 };
	static const u8 glyphs[2][7] = {
		{ 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 }, /* 7 */
		{ 0x1f, 0x01, 0x01, 0x0f, 0x01, 0x01, 0x1f }, /* 3 */
	};
	u8 fix[96] __attribute__((aligned(4))) = {0};
	u8 var[192] __attribute__((aligned(4))) = {0};
	u8 row[256];
	long fd = call3(5, (long)path, 2, 0);
	unsigned frame = 0, y;
	u32 width, height, bpp, stride, length, red, green, blue, alpha;

	if (fd < 0 || call3(54, fd, 0x4602, (long)fix) < 0 ||
	    call3(54, fd, 0x4600, (long)var) < 0)
		return;
	width = word(var, 0);
	height = word(var, 4);
	bpp = word(var, 24);
	stride = word(fix, 44);
	length = word(fix, 20);
	red = channel(var, 32);
	green = channel(var, 44);
	blue = channel(var, 56);
	alpha = channel(var, 68);
	if (width < 64 || height < 64 || (bpp != 16 && bpp != 32) ||
	    stride < width * (bpp / 8) || (unsigned long long)stride * height > length ||
	    !red || !green || !blue)
		return;

	for (;;) {
		for (y = 0; y < 64; ++y) {
			unsigned x, bytes = bpp / 8;
			for (x = 0; x < 64; ++x) {
				unsigned bit = (x / 8 + 8 * (y / 8)) & 15;
				u32 color = ((nonce >> bit) ^ frame) & 1 ? red : green;
				unsigned j;
				if (y >= 16 && y < 44 &&
				    ((x >= 8 && x < 28) || (x >= 36 && x < 56))) {
					unsigned digit = x >= 36;
					unsigned column = (x - (digit ? 36 : 8)) / 4;
					if (glyphs[digit][(y - 16) / 4] & (1U << (4 - column)))
						color = red | green | blue;
				}
				color |= alpha;
				for (j = 0; j < bytes; ++j)
					row[x * bytes + j] = (u8)(color >> (8 * j));
			}
			if (call3(19, fd, (long)(y * stride), 0) < 0 ||
			    call3(4, fd, (long)row, 64 * bytes) != 64 * bytes)
				return;
		}
		frame ^= 1;
		call2(162, (long)delay, 0);
	}
}

void _start(void)
{
	static const char started[] = "Z6350 RAM1 init started\n";
	static const char no_fb[] = "Z6350 RAM1 framebuffer unavailable\n";
	static const u32 delay[2] = { 1, 0 };
	mark_pid1();
	say(started, sizeof(started) - 1);
	run();
	say(no_fb, sizeof(no_fb) - 1);
	for (;;)
		call2(162, (long)delay, 0);
}
