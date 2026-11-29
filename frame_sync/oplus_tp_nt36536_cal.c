/*
 * oplus_tp_nt36536_cal.c — 触摸坐标定向修正（并入主模块，属于可选增强）
 *
 * 2026-11-29 重写（v2 定向修正）：
 *   废弃旧"滑动增益放大"（手指不动就无效，做不了自瞄）。
 *   新机制：矩形区域内的手指触点，把实际上报坐标朝"目标屏幕点"拨正，
 *   可叠加开火压枪下压；手指离开矩形 → 原样通过，零行为。
 *   修正模型：out = cur + (目标 - 屏幕中心) × 强度% + 压枪下压
 *             ——每帧把准心朝目标拨"剩余距离"的百分比，接近目标自动收敛。
 *
 * 挂点：input_event（输入核心层，编进 vmlinux，全机唯一符号）。
 *   不挂 nvt_get_touch_points 的原因：该符号在 4 个 novatek 触摸模块里都有，
 *   kallsyms_lookup_name 只命中首个（nt36672c，非本机活跃模块），会挂到死代码。
 *   input_event 是输入子系统统一入口，任何触摸 IC 的上报都过这里，
 *   对本机与 6.6 通用版都最稳。
 *
 * 坐标域：内核侧拿到的是像素值（input_dev->absinfo[code].minimum/maximum），
 *   本模块内部统一换算成 12 位域（0..4095，中心 2048）做矩形过滤/目标计算，
 *   与用户态 ABI（TP_AIM/TP_CAL_AREA/TP_RECOIL 均为 12 位域）保持一致。
 *
 * 安全：
 *   · 挂不上静默跳过（返回 0），不影响主模块任何功能
 *   · 默认关闭，由前端下发 CMD_TP_AIM 才开启
 *   · 只改 EV_ABS 的 X/Y 值，其余事件原样
 *   · 目标符号名以异或形式存放，避免明文出现在 strings 输出里
 */
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/input.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/math.h>

#include "oplus_tp_nt36536_cal.h"

#define TP_COORD_MAX    4095
#define TP_CENTER       2048          /* 12 位域屏幕中心（准心） */
#define TP_DEADZONE     8             /* 目标距准心 < 此值(12位域) 停止修正 */
#define TP_STEP_MAX     128           /* 每次修正步长上限(12位域)；×str% 缩放 */
#define TP_MAX_SLOT     16
#define TP_RATE_MAX     512           /* 外包增量钳制上限(12位域/报文) */
#define TP_OFF_MAX      8192          /* 累积位移钳制(约2倍屏宽,防无限增长) */

/* EV_ABS / MT 事件码（与 linux/input-event-codes.h 一致，显式写出避免头文件差异） */
#define TP_EV_ABS       0x03
#define TP_ABS_MT_SLOT  0x2f
#define TP_ABS_MT_X     0x35
#define TP_ABS_MT_Y     0x36
#define TP_ABS_MT_TRACKING_ID 0x39    /* MT-B 按下/抬手标记（value=-1=抬手） */

/* 2026-11-29 挂点修正：OPLUS 内核对触摸数据有直通优化，IC 上报绕过 input_event
 * （kprobe 实测注册成功但 pre_handler 永不触发），input_handle_event 才是
 * 触摸数据必经的总闸（注入/按键/触摸所有 EV_ABS 都过它）。
 * 函数签名与 input_event 完全一致：(dev, type, code, value)。
 * 目标符号名（异或 0x5A 存放，运行时还原，避免明文）："input_handle_event"
 * 【字节已逐一对表验算：e=0x65→0x3F，u=0x75→0x2F，v=0x76→0x2C，勿混淆】 */
static const u8 tp_sym_x[] = {
	0x33, 0x34, 0x2A, 0x2F, 0x2E, 0x05, 0x32, 0x3B, 0x34,
	0x3E, 0x36, 0x3F, 0x05, 0x3F, 0x2C, 0x3F, 0x34, 0x2E
};

static char tp_sym_name[32];
static struct kprobe tp_kp;
static volatile int tp_ok;

/* ---- 定向修正状态（spinlock 保护） ---- */
static volatile int tp_aim_on;          /* 定向修正总开关 */
static volatile int tp_aim_tx;          /* 目标屏幕 X（12 位） */
static volatile int tp_aim_ty;          /* 目标屏幕 Y（12 位） */
static volatile int tp_aim_strength;    /* 每帧拨剩余距离 %（0..100） */
static volatile int tp_recoil_on;       /* 开火压枪开关 */
static volatile int tp_recoil_val;      /* 每次修正下压量（0..100，12 位域） */
static volatile int tp_sample = 2;      /* 每 N 次修正机会修一次（1..8） */

/* 修正作用矩形（12 位报文坐标，默认全屏；前端用 TP_CAL_AREA 下发） */
static volatile int tp_x0 = 0, tp_x1 = TP_COORD_MAX;
static volatile int tp_y0 = 0, tp_y1 = TP_COORD_MAX;

static int tp_cnt;                      /* 采样计数器 */
static int tp_hits;                     /* 触摸 X/Y 事件到达 hook 的总数 */
static int tp_corr;                     /* 实际写回修正的次数（过了矩形+采样+死区） */
static DEFINE_SPINLOCK(tp_lock);

/* MT-B 协议逐 slot 记录：当前 slot + X 事件给 Y 事件预留的修正量（像素） */
static volatile int tp_slot;
static int tp_pend_y[TP_MAX_SLOT];

/* ---- 外包位移模式状态（2026-11-29：前端算 rate，内核只积分+施加） ----
 * 游戏转视角吃"相邻报文差值"，恒定偏移只产生一次增量后停摆（拉枪弱根因）。
 * 所以前端下发"每报文增量 rate"，内核逐报文积分成 offset 再施加，
 * 每报文都产生增量 → 准星被持续拉动。方向/步长/死区/曲线全在前端，
 * 以后调拉枪手感只改 gfxserver，不再编译内核。 */
static volatile int tp_ext_engaged; /* 外包路径接管（最后模式命令生效：TP_EXT 置1 TP_AIM 清0） */
static volatile int tp_ext_on;      /* 积分开关：0=冻结但继续施加当前 offset（防准星回弹） */
static volatile int tp_ext_rx;      /* 每报文 X 增量（12 位域，-512..512） */
static volatile int tp_ext_ry;      /* 每报文 Y 增量 */
static volatile int tp_ext_noclamp; /* 1=不钳制，允许上报值越出 absinfo 边界 */
static int tp_off_x[TP_MAX_SLOT];   /* 每 slot 累积位移（12 位域） */
static int tp_off_y[TP_MAX_SLOT];
/* 每 slot 最近一次真实触点坐标（12位域，含无 offset 的原值）：
 * X 事件只带 X、Y 事件只带 Y，做二维矩形门控需要另一轴的上一次值（一帧滞后可忽略） */
static int tp_last_x[TP_MAX_SLOT] = { [0 ... TP_MAX_SLOT - 1] = TP_CENTER };
static int tp_last_y[TP_MAX_SLOT] = { [0 ... TP_MAX_SLOT - 1] = TP_CENTER };

/* 像素值 → 12 位域 */
static inline int tp_px2raw(int px, int min, int max)
{
	long r;

	if (max <= min)
		return 0;
	r = (long)(px - min) * TP_COORD_MAX;
	return (int)(r / (max - min));
}

/* 12 位域 → 像素修正量（先乘 (max-min) 再除 4095，避免丢精度） */
static inline int tp_raw2px_delta(int raw, int min, int max)
{
	return (int)((long)raw * (max - min) / TP_COORD_MAX);
}

static int tp_event_pre(struct kprobe *p, struct pt_regs *regs)
{
	struct input_dev *dev = (struct input_dev *)(uintptr_t)regs->regs[0];
	unsigned int type = (unsigned int)regs->regs[1];
	unsigned int code = (unsigned int)regs->regs[2];
	int value = (int)regs->regs[3];
	struct input_absinfo *ai;
	unsigned long flags;
	int on, tx, ty, str, rec_on, rec_val, sample;
	int x0, x1, y0, y1, min, max, cur12;
	int rx, ry, corr_x = 0, corr_y = 0;
	int ext_eng, ext_on, erx, ery, noclamp, off;

	if (!tp_aim_on && !tp_ext_engaged)
		return 0;
	if (type != TP_EV_ABS)
		return 0;
	if (code != TP_ABS_MT_SLOT && code != TP_ABS_MT_X && code != TP_ABS_MT_Y &&
	    code != TP_ABS_MT_TRACKING_ID)
		return 0;
	if (!dev)
		return 0;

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
	ext_eng = tp_ext_engaged;
	ext_on  = tp_ext_on;
	erx     = tp_ext_rx;
	ery     = tp_ext_ry;
	noclamp = tp_ext_noclamp;

	if (code == TP_ABS_MT_SLOT) {
		if (value >= 0 && value < TP_MAX_SLOT)
			tp_slot = value;
		spin_unlock_irqrestore(&tp_lock, flags);
		return 0;
	}

	/* 抬手：清零该 slot 累积位移（外包冻结语义的自然出口） */
	if (code == TP_ABS_MT_TRACKING_ID) {
		if (value == -1 && tp_slot >= 0 && tp_slot < TP_MAX_SLOT) {
			tp_off_x[tp_slot] = 0;
			tp_off_y[tp_slot] = 0;
			tp_pend_y[tp_slot] = 0;
			/* 新触点位置未知：置中心（通常落在矩形内，不阻塞首帧判定） */
			tp_last_x[tp_slot] = TP_CENTER;
			tp_last_y[tp_slot] = TP_CENTER;
		}
		spin_unlock_irqrestore(&tp_lock, flags);
		return 0;
	}

	ai = &dev->absinfo[code];
	min = ai->minimum;
	max = ai->maximum;
	if (max <= min) {
		spin_unlock_irqrestore(&tp_lock, flags);
		return 0;
	}

	cur12 = tp_px2raw(value, min, max);

	if (code == TP_ABS_MT_X) {
		tp_last_x[tp_slot] = cur12;
		/* 区域过滤：X 不在矩形内 → 原样放过（按真实手指位置判定，不含 offset） */
		if (cur12 < x0 || cur12 > x1) {
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}

		/* 外包路径：积分 rate → 施加 offset。采样间修不适用（积分模型
		 * 若跳报文施加会打出锯齿抖动），平滑度由前端调 rate 实现。 */
		if (ext_eng) {
			int dpx, nv;

			/* 二维门控（2026-11-30）：手指必须在矩形「内」才算，
			 * 另一轴取最近一次真实坐标。单轴门控会让矩形上/下方的
			 * 手指仍被修正 X —— 用户实测"范围外也会拉枪"的根因。
			 * 离开矩形同时清零累积量：否则手指回来时 offset 一次性
			 * 全部补上，准心会猛跳（清零期间本来就不施加，无可见影响）。 */
			if (tp_last_y[tp_slot] < y0 || tp_last_y[tp_slot] > y1) {
				tp_off_x[tp_slot] = 0;
				tp_off_y[tp_slot] = 0;
				spin_unlock_irqrestore(&tp_lock, flags);
				return 0;
			}

			if (ext_on) {
				off = tp_off_x[tp_slot] + erx;
				if (off > TP_OFF_MAX) off = TP_OFF_MAX;
				if (off < -TP_OFF_MAX) off = -TP_OFF_MAX;
				tp_off_x[tp_slot] = off;
			} else {
				off = tp_off_x[tp_slot];
			}
			dpx = tp_raw2px_delta(off, min, max);
			nv = value + dpx;
			if (!noclamp) {
				if (nv < min) nv = min;
				if (nv > max) nv = max;
			}
			regs->regs[3] = (long)nv;
			if (dpx)
				tp_corr++;
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}

		/* 采样：每 N 次修正机会只修一次，其余原样通过 */
		if (++tp_cnt < sample) {
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}
		tp_cnt = 0;

		/* 固定步长吸附（2026-11-29 重写修正模型）：
		 * 旧"剩余偏移×百分比"导致目标越靠近中心拉枪越弱，停在死区边缘几乎无感。
		 * 改为朝目标方向每次拨固定步长（str%=步长系数），目标没对准就持续有力拉，
		 * 进死区才停；step 不越过 dist，防过冲振荡。
		 * 同时修 Y 修正用 X absinfo 换算的 bug（pend_y 改存 12 位域，Y 事件按 Y 轴换算）。 */
		rx = tx - TP_CENTER;
		ry = ty - TP_CENTER;
		{
			long d2 = (long)rx * rx + (long)ry * ry;
			if (d2 <= (long)TP_DEADZONE * TP_DEADZONE) {
				corr_x = 0; corr_y = 0;
			} else {
				int dist = int_sqrt((u32)d2);
				int step = TP_STEP_MAX * str / 100;
				if (step > dist) step = dist;
				corr_x = (int)((long)rx * step / dist);
				corr_y = (int)((long)ry * step / dist);
				tp_corr++;
			}
		}
		if (rec_on)
			corr_y += rec_val;

		/* 转成像素修正量并写回 X */
		{
			int dpx = tp_raw2px_delta(corr_x, min, max);
			int nv = value + dpx;

			if (nv < min) nv = min;
			if (nv > max) nv = max;
			regs->regs[3] = (long)nv;
			/* Y 修正量按 12 位域暂存，Y 事件到达时按 Y 轴 absinfo 换算 */
			tp_pend_y[tp_slot] = corr_y;
		}
	} else {	/* TP_ABS_MT_Y */
		/* 区域过滤：Y 不在矩形内 → 原样放过（按真实手指位置判定） */
		if (ext_eng) {
			int dpy, nv;

			tp_last_y[tp_slot] = cur12;
			if (cur12 < y0 || cur12 > y1) {
				tp_off_x[tp_slot] = 0;
				tp_off_y[tp_slot] = 0;
				spin_unlock_irqrestore(&tp_lock, flags);
				return 0;
			}
			/* 二维门控：X 也必须在矩形内（取最近一次真实 X）；离开则清零累积量防回跳 */
			if (tp_last_x[tp_slot] < x0 || tp_last_x[tp_slot] > x1) {
				tp_off_x[tp_slot] = 0;
				tp_off_y[tp_slot] = 0;
				spin_unlock_irqrestore(&tp_lock, flags);
				return 0;
			}
			if (ext_on) {
				off = tp_off_y[tp_slot] + ery;
				if (off > TP_OFF_MAX) off = TP_OFF_MAX;
				if (off < -TP_OFF_MAX) off = -TP_OFF_MAX;
				tp_off_y[tp_slot] = off;
			} else {
				off = tp_off_y[tp_slot];
			}
			dpy = tp_raw2px_delta(off, min, max);
			nv = value + dpy;
			if (!noclamp) {
				if (nv < min) nv = min;
				if (nv > max) nv = max;
			}
			regs->regs[3] = (long)nv;
			if (dpy)
				tp_corr++;
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}

		corr_y = tp_pend_y[tp_slot];
		tp_pend_y[tp_slot] = 0;
		if (!corr_y) {
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}
		/* 区域过滤：Y 不在矩形内 → 原样放过 */
		if (cur12 < y0 || cur12 > y1) {
			spin_unlock_irqrestore(&tp_lock, flags);
			return 0;
		}
		{
			int nv = value + tp_raw2px_delta(corr_y, min, max);

			if (nv < min) nv = min;
			if (nv > max) nv = max;
			regs->regs[3] = (long)nv;
		}
	}

	spin_unlock_irqrestore(&tp_lock, flags);
	(void)on;
	return 0;
}

int oplus_tp_cal_init(void)
{
	int i;

	for (i = 0; i < (int)sizeof(tp_sym_x); i++)
		tp_sym_name[i] = (char)(tp_sym_x[i] ^ 0x5A);
	tp_sym_name[sizeof(tp_sym_x)] = '\0';

	/* input_event 是 vmlinux 唯一符号，直接按名解析即可 */
	memset(&tp_kp, 0, sizeof(tp_kp));
	tp_kp.symbol_name = tp_sym_name;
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
	int i;

	spin_lock_irqsave(&tp_lock, flags);
	tp_aim_on = 0;
	tp_recoil_on = 0;
	tp_cnt = 0;
	tp_ext_engaged = 0;
	tp_ext_on = 0;
	tp_ext_rx = 0;
	tp_ext_ry = 0;
	tp_ext_noclamp = 0;
	for (i = 0; i < TP_MAX_SLOT; i++) {
		tp_pend_y[i] = 0;
		tp_off_x[i] = 0;
		tp_off_y[i] = 0;
		tp_last_x[i] = TP_CENTER;
		tp_last_y[i] = TP_CENTER;
	}
	spin_unlock_irqrestore(&tp_lock, flags);
}

int oplus_tp_cal_hits(void)
{
	return tp_hits;
}

/* 2026-11-29 诊断接口：TP_STATUS 命令用。
 * 返回 (tp_ok<<31)|(tp_aim_on<<30)|((tp_corr&0x3FFF)<<16)|(tp_hits&0xFFFF)
 * hits=触摸事件到达 hook 总数；corr=实际写回修正的次数（过矩形+采样+死区）。 */
int oplus_tp_cal_state(void)
{
	unsigned long flags;
	int on, h, cr;

	spin_lock_irqsave(&tp_lock, flags);
	on = tp_aim_on;
	h = tp_hits;
	cr = tp_corr;
	spin_unlock_irqrestore(&tp_lock, flags);
	return (tp_ok << 31) | (on << 30) | ((cr & 0x3FFF) << 16) | (h & 0xFFFF);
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

	/* 首次开启时若还没挂上（输入核心不可能缺失，仅为防御），再试一次 */
	if (enable && !tp_ok)
		oplus_tp_cal_init();

	if (tx < 0) tx = 0;
	if (tx > TP_COORD_MAX) tx = TP_COORD_MAX;
	if (ty < 0) ty = 0;
	if (ty > TP_COORD_MAX) ty = TP_COORD_MAX;
	if (strength < 0) strength = 0;
	if (strength > 100) strength = 100;

	spin_lock_irqsave(&tp_lock, flags);
	tp_ext_engaged = 0;	/* 最后模式命令生效：TP_AIM 接管时外包路径退出 */
	tp_aim_on = enable ? 1 : 0;
	tp_aim_tx = tx;
	tp_aim_ty = ty;
	tp_aim_strength = strength;
	if (!enable)
		tp_cnt = 0;
	spin_unlock_irqrestore(&tp_lock, flags);
	return 0;
}

/* 外包位移模式（2026-11-29）：内核只积分+施加，算法全在前端。
 * enable=1 每报文 offset+=rate；enable=0 冻结（继续施加防回弹），
 * 抬手(TRACKING_ID=-1)自动清零。flags bit0=不钳制 bit1=立即清零 offset。 */
int oplus_tp_cal_ext(int enable, int rx, int ry, int flags)
{
	unsigned long fl;

	if (rx < -TP_RATE_MAX) rx = -TP_RATE_MAX;
	if (rx > TP_RATE_MAX) rx = TP_RATE_MAX;
	if (ry < -TP_RATE_MAX) ry = -TP_RATE_MAX;
	if (ry > TP_RATE_MAX) ry = TP_RATE_MAX;

	if (enable && !tp_ok)
		oplus_tp_cal_init();

	spin_lock_irqsave(&tp_lock, fl);
	tp_ext_engaged = 1;
	tp_ext_on = enable ? 1 : 0;
	tp_ext_rx = rx;
	tp_ext_ry = ry;
	tp_ext_noclamp = flags & 1;
	if (flags & 2) {
		int i;

		for (i = 0; i < TP_MAX_SLOT; i++) {
			tp_off_x[i] = 0;
			tp_off_y[i] = 0;
			tp_pend_y[i] = 0;
		}
	}
	spin_unlock_irqrestore(&tp_lock, fl);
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
