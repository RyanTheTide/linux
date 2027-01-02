// SPDX-License-Identifier: GPL-2.0-only
/* Tiny static RAM-boot marker with a bounded PMU watchdog keepalive. */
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

static long sleep_seconds(unsigned seconds)
{
	/* ARM syscall 162 is time32 and absent with COMPAT_32BIT_TIME=n.
	 * syscall 407 is clock_nanosleep_time64; __kernel_timespec has
	 * two 64-bit members even for this 32-bit userspace.
	 */
	const long long request[2] = { seconds, 0 };

	return call6(407, 1, 0, (long)request, 0, 0, 0);
}

static int wait_one_second_by_clock(void)
{
	long long start[2], now[2], target;

	/* Reading CLOCK_MONOTONIC does not wait for a timer interrupt. This
	 * diagnostic path deliberately spins: if the counter stalls, the
	 * existing stock watchdog still forces recovery.
	 */
	if (call2(403, 1, (long)start) != 0)
		return 0;
	target = start[0] + 1;
	for (;;) {
		if (call2(403, 1, (long)now) != 0)
			return 0;
		if (now[0] > target ||
		    (now[0] == target && now[1] >= start[1]))
			return 1;
		__asm__ volatile("yield" ::: "memory");
	}
}

static void mark_trace_lane(unsigned lane)
{
	/* The stock allocator can stage the image at any aligned address in
	 * its second RAM bank. Find the fresh trace once, before writing PID 1.
	 * Older traces have lane 31 set and cannot be selected here.
	 */
	static const char path[] = "/dev/mem";
	static u32 source;
	long fd;
	long mapped;
	volatile u8 *trace;
	unsigned i, matches;
	u32 candidate;

	if (lane < 31 || lane > 51)
		return;
	fd = call3(5, (long)path, 2, 0);
	if (fd < 0)
		return;
	if (!source) {
		for (candidate = 0x9e400000; candidate <= 0xa4000000;
		     candidate += 0x200000) {
			mapped = call6(192, 0, 0x40000, 3, 1, fd,
				       (candidate + 0x180000) >> 12);
			if (mapped < 0 && mapped >= -4095)
				continue;
			trace = (volatile u8 *)mapped;
			matches = 0;
			for (i = 0; i < 16; ++i) {
				volatile u32 *row = (volatile u32 *)(trace + i * 0x4000);
				matches += row[0] == 0x73a500a5 &&
					   row[30] == 0x73a500a5 && row[31] == 0;
			}
			call2(91, mapped, 0x40000);
			if (matches >= 8) {
				source = candidate;
				break;
			}
		}
	}
	if (!source)
		goto close_mem;
	mapped = call6(192, 0, 0x40000, 3, 1, fd,
		       (source + 0x180000) >> 12);
	if (mapped < 0 && mapped >= -4095)
		goto close_mem;
	trace = (volatile u8 *)mapped;
	for (i = 0; i < 16; ++i)
		matches += *(volatile u32 *)(trace + i * 0x4000) == 0x73a500a5;
	if (matches >= 8) {
		for (i = 0; i < 16; ++i)
			*(volatile u32 *)(trace + i * 0x4000 + lane * 4) = 0x73a500a5;
		__asm__ volatile("dsb sy" ::: "memory");
	}
	call2(91, mapped, 0x40000);
close_mem:
	call3(6, fd, 0, 0);
}

struct watchdog {
	long fd, pmu, ckc;
	unsigned kicks;
};

static int syscall_error(long value)
{
	return value < 0 && value >= -4095;
}

static void watchdog_close(struct watchdog *wdt)
{
	if (wdt->pmu && !syscall_error(wdt->pmu))
		call2(91, wdt->pmu, 4096);
	if (wdt->ckc && !syscall_error(wdt->ckc))
		call2(91, wdt->ckc, 4096);
	if (wdt->fd >= 0)
		call3(6, wdt->fd, 0, 0);
	wdt->fd = -1;
	wdt->pmu = 0;
	wdt->ckc = 0;
}

static int watchdog_begin(struct watchdog *wdt)
{
	static const char path[] = "/dev/mem";
	volatile u32 *pmu, *ckc;

	wdt->fd = call3(5, (long)path, 2, 0);
	if (wdt->fd < 0)
		return 0;
	wdt->pmu = call6(192, 0, 4096, 3, 1, wdt->fd, 0x74400);
	wdt->ckc = call6(192, 0, 4096, 1, 1, wdt->fd, 0x74000);
	if (syscall_error(wdt->pmu) || syscall_error(wdt->ckc))
		goto fail;
	pmu = (volatile u32 *)wdt->pmu;
	ckc = (volatile u32 *)wdt->ckc;
	if (pmu[2] != 0x80003939 || ckc[0x80 / 4] != 0x24000000)
		goto fail;
	return 1;
fail:
	watchdog_close(wdt);
	return 0;
}

static int watchdog_kick(struct watchdog *wdt)
{
	volatile u32 *pmu = (volatile u32 *)wdt->pmu;
	volatile u32 *ckc = (volatile u32 *)wdt->ckc;

	if (pmu[2] != 0x80003939 || ckc[0x80 / 4] != 0x24000000)
		return 0;
	pmu[2] = 0xc0003939;
	__asm__ volatile("dsb sy" ::: "memory");
	if (!(pmu[2] & (1U << 30)))
		return 0;
	pmu[2] = 0x80003939;
	__asm__ volatile("dsb sy" ::: "memory");
	return pmu[2] == 0x80003939;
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
	/* ARM EABI: open=5, write=4, ioctl=54, lseek=19. */
	static const char path[] = "/dev/fb0";
	static const u32 nonce = 0x5a6c;
	static const u8 glyphs[2][7] = {
		{ 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 }, /* 7 */
		{ 0x1f, 0x01, 0x01, 0x0f, 0x01, 0x01, 0x1f }, /* 3 */
	};
	u8 fix[96] __attribute__((aligned(4))) = {0};
	u8 var[192] __attribute__((aligned(4))) = {0};
	u8 row[256];
	struct watchdog wdt = { .fd = -1, .pmu = 0, .ckc = 0, .kicks = 0 };
	int keeping_alive;
	long fd = call3(5, (long)path, 2, 0);
	unsigned frame = 0, sleeps = 0, frames = 0, y;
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
	mark_trace_lane(35);
	keeping_alive = watchdog_begin(&wdt);
	if (keeping_alive)
		mark_trace_lane(36);

	for (;;) {
		if (frames == 1)
			mark_trace_lane(39);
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
			    call3(4, fd, (long)row, 64 * bytes) != 64 * bytes) {
				mark_trace_lane(44);
				return;
			}
		}
		if (++frames == 2)
			mark_trace_lane(40);
		if (frames == 5)
			mark_trace_lane(48);
		if (frames == 10)
			mark_trace_lane(49);
		if (frames == 20)
			mark_trace_lane(50);
		frame ^= 1;
		if (!wait_one_second_by_clock()) {
			mark_trace_lane(51);
			return;
		}
		if (sleeps++ == 0)
			mark_trace_lane(37);
		if (frames == 2)
			mark_trace_lane(41);
		if (keeping_alive && wdt.kicks < 60) {
			if (wdt.kicks == 0)
				mark_trace_lane(38);
			if (wdt.kicks == 1)
				mark_trace_lane(42);
			if (!watchdog_kick(&wdt)) {
				watchdog_close(&wdt);
				keeping_alive = 0;
			} else {
				wdt.kicks++;
				if (wdt.kicks == 1)
					mark_trace_lane(32);
				if (wdt.kicks == 2)
					mark_trace_lane(43);
				if (wdt.kicks == 5)
					mark_trace_lane(45);
				if (wdt.kicks == 10)
					mark_trace_lane(46);
				if (wdt.kicks == 20)
					mark_trace_lane(47);
				if (wdt.kicks == 30)
					mark_trace_lane(33);
				if (wdt.kicks == 60) {
					mark_trace_lane(34);
					watchdog_close(&wdt);
					keeping_alive = 0;
				}
			}
		}
	}
}

void _start(void)
{
	static const char started[] = "Z6350 RAM1 init started\n";
	static const char no_fb[] = "Z6350 RAM1 framebuffer unavailable\n";
	mark_trace_lane(31);
	say(started, sizeof(started) - 1);
	run();
	say(no_fb, sizeof(no_fb) - 1);
	for (;;)
		sleep_seconds(1);
}
