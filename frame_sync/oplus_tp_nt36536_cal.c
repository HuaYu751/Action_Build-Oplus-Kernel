/*
 * oplus_tp_nt36536_cal.c — 触摸坐标定向修正（并入主模块，属于可选增强）
 *
 * 2026-11-29 重写（v2 定向修正）：
 *   废弃旧"滑动增益放大"（手指不动就无效，做不了自瞄）。
 *   新机制：矩形区域内存在手指触点时，把实际上报 X/Y 朝"目标屏幕点"拨正，
 *   可叠加开火压枪下压；手指离开矩形 → 原样通过，零行为。
 *   修正模型：out = cur + (目标 - 屏幕中心) × 强度% + 压枪下压
 *             ——每帧把准心朝目标拨"剩余距离"的百分比，接近目标自动收敛。
 *
 * 报文格式依据：反汇编 nvt_get_touch_points（0x234c）实测
 *   点数据 buf+0x34，每点 6 字节：
 *     buf[i+1] = (编号+1)<<3 | (状态+1)
 *     Y = (buf[i+2] << 4) | (buf[i+4] >> 4)
 *     X = (buf[i+3] << 4) | (buf[i+4] & 0x0F)
 *
 * 安全：
 *   · 找不到目标函数时静默跳过（返回 0），不影响主模块任何功能
 *   · 默认关闭，由前端下发 CMD_TP_AIM 才开启
 *   · 只改坐标字节，其余原样
 *   · 目标函数名以异或形式存放，避免明文出现在 strings 输出里
 */
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/kallsyms.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "oplus_tp_nt36536_cal.h"

#define TP_PT_BASE      0x34
#define TP_PT_STRIDE    6
#define TP_PT_MAX       10
#define TP_COORD_MAX    4095
#define TP_CENTER       2048          /* 12 位域屏幕中心（准心） */
#define TP_DEADZONE     8             /* 目标距准心 < 此值(12位域) 停止修正 */

/* 目标模块名 + 函数名（异或 0x5A 存放，运行时还原，避免明文）。
 * 必须按模块精确定位：nvt_get_touch_points 在 4 个 novatek 触摸模块里都有，
 * kallsyms_lookup_name 按名解析只会命中第一个（nt36672c，非本机活跃模块），
 * kprobe 会挂到死代码上导致自瞄无声失效。本机活跃触摸驱动 = nt36536（dmesg 实证）。 */
static const u8 tp_mod_x[] = {
	0x35, 0x2A, 0x36, 0x2F, 0x29, 0x05, 0x38, 0x29, 0x2A, 0x05,
	0x2E, 0x2A, 0x05, 0x34, 0x2E, 0x69, 0x6C, 0x6F, 0x69, 0x6C,
	0x05, 0x34, 0x35, 0x3C, 0x36, 0x3B, 0x29, 0x32
};
static const u8 tp_sym_x[] = {
	0x34, 0x2C, 0x2E, 0x05, 0x3D, 0x3F, 0x2E, 0x05, 0x2E, 0x35,
	0x2F, 0x39, 0x32, 0x05, 0x2A, 0x35, 0x33, 0x34, 0x2E, 0x29
};

static char tp_mod_name[40];
static char tp_sym_name[32];
static struct kprobe tp_kp;
static volatile int tp_ok;

struct tp_sym_look {
	const char *mod;
	const char *sym;
	unsigned long addr;
};

static int tp_sym_cb(void *data, const char *name, struct module *mod,
		     unsigned long addr)
{
	struct tp_sym_look *l = data;

	if (mod && mod->name && name &&
	    strcmp(name, l->sym) == 0 && strcmp(mod->name, l->mod) == 0) {
		l->addr = addr;
		return 1;	/* 命中即停 */
	}
	return 0;
}

/* ---- 定向修正状态（全部 spinlock 保护） ---- */
static volatile int tp_aim_on;          /* 定向修正总开关 */
static volatile int tp_aim_tx;          /* 目标屏幕 X（12 位） */
static volatile int tp_aim_ty;          /* 目标屏幕 Y（12 位） */
static volatile int tp_aim_strength;    /* 每帧拨剩余距离 %（0..100） */
static volatile int tp_recoil_on;       /* 开火压枪开关 */
static volatile int tp_recoil_val;      /* 每次修正下压量（0..100，12 位域） */
static volatile int tp_sample = 2;      /* 每 N 份报文修正一次（1..8） */

/* 修正作用矩形（12 位报文坐标，默认全屏；前端用 TP_CAL_AREA 下发） */
static volatile int tp_x0 = 0, tp_x1 = TP_COORD_MAX;
static volatile int tp_y0 = 0, tp_y1 = TP_COORD_MAX;

static int tp_cnt;                      /* 采样计数器 */
static int tp_hits;
static DEFINE_SPINLOCK(tp_lock);

static inline int tp_get_x(const u8 *p)
{
	return ((int)p[3] << 4) | ((int)p[4] & 0x0F);
}

static inline int tp_get_y(const u8 *p)
{
	return ((int)p[2] << 4) | (((int)p[4] >> 4) & 0x0F);
}

static inline void tp_set_x(u8 *p, int v)
{
	if (v < 0) v = 0;
	if (v > TP_COORD_MAX) v = TP_COORD_MAX;
	p[3] = (u8)((v >> 4) & 0xFF);
	p[4] = (u8)((p[4] & 0xF0) | (v & 0x0F));
}

static inline void tp_set_y(u8 *p, int v)
{
	if (v < 0) v = 0;
	if (v > TP_COORD_MAX) v = TP_COORD_MAX;
	p[2] = (u8)((v >> 4) & 0xFF);
	p[4] = (u8)(((v & 0x0F) << 4) | (p[4] & 0x0F));
}

static int tp_event_pre(struct kprobe *p, struct pt_regs *regs)
{
	u8 *buf;
	int cnt, i;
	unsigned long flags;
	int on, tx, ty, str, rec_on, rec_val, sample;
	int x0, x1, y0, y1;

	if (!tp_aim_on)
		return 0;

	buf = (u8 *)(uintptr_t)regs->regs[0];
	cnt = (int)regs->regs[2];
	if (!buf || cnt <= 0)
		return 0;
	if (cnt > TP_PT_MAX)
		cnt = TP_PT_MAX;

	spin_lock_irqsave(&tp_lock, flags);
	tp_hits++;

	on     = tp_aim_on;
	tx     = tp_aim_tx;
	ty     = tp_aim_ty;
	str    = tp_aim_strength;
	rec_on = tp_recoil_on;
	rec_val= tp_recoil_val;
	sample = tp_sample;
	x0 = tp_x0; x1 = tp_x1; y0 = tp_y0; y1 = tp_y1;

	for (i = 0; i < cnt; i++) {
		u8 *pt = buf + TP_PT_BASE + i * TP_PT_STRIDE;
		int id = (pt[1] >> 3) - 1;
		int st = (pt[1] & 0x07) - 1;
		int x, y, rx, ry;

		if (id < 0 || id >= TP_PT_MAX)
			continue;
		if (st < 0 || st > 1)     /* 0=按下 1=移动/保持；其余（松开/无效）不改 */
			continue;

		x = tp_get_x(pt);
		y = tp_get_y(pt);

		/* 区域过滤：不在矩形内的触点原样放过 */
		if (x < x0 || x > x1 || y < y0 || y > y1)
			continue;

		/* 采样：每 N 份报文只修第 N 份，其余原样通过 */
		if (++tp_cnt < sample)
			continue;
		tp_cnt = 0;

		/* 修正向量 = 目标 - 屏幕中心（12 位域）；死区收敛 */
		rx = tx - TP_CENTER;
		ry = ty - TP_CENTER;
		if (rx > -TP_DEADZONE && rx < TP_DEADZONE &&
		    ry > -TP_DEADZONE && ry < TP_DEADZONE) {
			rx = 0;
			ry = 0;
		}

		/* out = cur + 剩余距离×强度% (+压枪下压)；限幅写回 */
		{
			long mx = (long)rx * str / 100;
			long my = (long)ry * str / 100;
			long nx, ny;

			if (rec_on)
				my += rec_val;

			nx = x + mx;
			ny = y + my;
			if (nx < 0) nx = 0;
			if (nx > TP_COORD_MAX) nx = TP_COORD_MAX;
			if (ny < 0) ny = 0;
			if (ny > TP_COORD_MAX) ny = TP_COORD_MAX;

			tp_set_x(pt, (int)nx);
			tp_set_y(pt, (int)ny);
		}
	}

	spin_unlock_irqrestore(&tp_lock, flags);
	(void)on;
	return 0;
}

int oplus_tp_cal_init(void)
{
	int i;
	struct tp_sym_look look;

	for (i = 0; i < (int)sizeof(tp_mod_x); i++)
		tp_mod_name[i] = (char)(tp_mod_x[i] ^ 0x5A);
	tp_mod_name[sizeof(tp_mod_x)] = '\0';
	for (i = 0; i < (int)sizeof(tp_sym_x); i++)
		tp_sym_name[i] = (char)(tp_sym_x[i] ^ 0x5A);
	tp_sym_name[sizeof(tp_sym_x)] = '\0';

	/* 在指定模块内精确解析符号地址（kallsyms_lookup_name 只给首个匹配，
	 * 4 个 novatek 模块重名时会挂错模块；回调里用模块名过滤保证唯一）。
	 * 触摸驱动若比本模块晚加载，这里 addr=0，由 TP_AIM 开启时重试。 */
	look.mod = tp_mod_name;
	look.sym = tp_sym_name;
	look.addr = 0;
	kallsyms_on_each_symbol(tp_sym_cb, &look);
	if (!look.addr)
		return 0;

	memset(&tp_kp, 0, sizeof(tp_kp));
	tp_kp.addr = (kprobe_opcode_t *)look.addr;
	tp_kp.pre_handler = tp_event_pre;

	if (register_kprobe(&tp_kp) != 0)
		return 0;

	tp_ok = 1;
	return 0;
}

void oplus_tp_cal_exit(void)
{
	if (tp_ok) {
		unregister_kprobe(&tp_kp);
		tp_ok = 0;
	}
}

/* 通道断开/复位：全关，防前端退出后内核仍在改坐标 */
void oplus_tp_cal_reset(void)
{
	unsigned long flags;

	spin_lock_irqsave(&tp_lock, flags);
	tp_aim_on = 0;
	tp_recoil_on = 0;
	tp_cnt = 0;
	spin_unlock_irqrestore(&tp_lock, flags);
}

int oplus_tp_cal_hits(void)
{
	return tp_hits;
}

int oplus_tp_cal_area(int x0, int x1, int y0, int y1)
{
	unsigned long flags;

	if (x0 < 0) x0 = 0;
	if (x1 > TP_COORD_MAX) x1 = TP_COORD_MAX;
	if (y0 < 0) y0 = 0;
	if (y1 > TP_COORD_MAX) y1 = TP_COORD_MAX;
	if (x1 < x0 || y1 < y0)
		return -EINVAL;

	spin_lock_irqsave(&tp_lock, flags);
	tp_x0 = x0;
	tp_x1 = x1;
	tp_y0 = y0;
	tp_y1 = y1;
	spin_unlock_irqrestore(&tp_lock, flags);
	return 0;
}

int oplus_tp_cal_aim(int enable, int tx, int ty, int strength)
{
	unsigned long flags;

	/* 首次开启时若还没挂上（触摸驱动可能比本模块晚加载），再试一次 */
	if (enable && !tp_ok)
		oplus_tp_cal_init();

	if (tx < 0) tx = 0;
	if (tx > TP_COORD_MAX) tx = TP_COORD_MAX;
	if (ty < 0) ty = 0;
	if (ty > TP_COORD_MAX) ty = TP_COORD_MAX;
	if (strength < 0) strength = 0;
	if (strength > 100) strength = 100;

	spin_lock_irqsave(&tp_lock, flags);
	tp_aim_on = enable ? 1 : 0;
	tp_aim_tx = tx;
	tp_aim_ty = ty;
	tp_aim_strength = strength;
	if (!enable)
		tp_cnt = 0;
	spin_unlock_irqrestore(&tp_lock, flags);
	return 0;
}

int oplus_tp_cal_recoil(int enable, int val, int sample)
{
	unsigned long flags;

	if (val < 0) val = 0;
	if (val > 100) val = 100;
	if (sample < 1) sample = 1;
	if (sample > 8) sample = 8;

	spin_lock_irqsave(&tp_lock, flags);
	tp_recoil_on = enable ? 1 : 0;
	tp_recoil_val = val;
	tp_sample = sample;
	spin_unlock_irqrestore(&tp_lock, flags);
	return 0;
}
