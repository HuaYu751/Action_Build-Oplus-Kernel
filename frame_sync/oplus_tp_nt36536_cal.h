/*
 * oplus_tp_nt36536_cal.h — 触摸定向修正接口（可选增强，挂不上不影响主功能）
 *
 * 2026-11-29 重写：废弃旧"滑动增益放大"，改为【定向修正实际上报 X/Y】：
 *   矩形区域内存在手指触点时，把上报坐标朝"目标屏幕点"拨正（每 N 份报文拨一次），
 *   可叠加开火压枪下压。手指离开矩形 → 原样通过，零行为。
 */
#pragma once

int  oplus_tp_cal_init(void);
void oplus_tp_cal_exit(void);

/* 通道断开/复位时强制全关（防止前端退出后内核还在改坐标） */
void oplus_tp_cal_reset(void);

int  oplus_tp_cal_hits(void);

/* 诊断（TP_STATUS 命令）：(tp_ok<<16)|(aim_on<<8)|(hits&0xFF) */
int  oplus_tp_cal_state(void);

/* 修正作用矩形（12 位报文坐标 0..4095）：只有矩形内的触点会被修正 */
int  oplus_tp_cal_area(int x0, int x1, int y0, int y1);

/* 定向修正：enable=开关 (tx,ty)=目标屏幕点(0..4095，通常=屏幕中心对应目标部位)
 * strength=每帧拨剩余距离百分比 0..100（50=每帧拨 50%，接近目标自动收敛） */
int  oplus_tp_cal_aim(int enable, int tx, int ty, int strength);

/* 压枪与采样率：enable=开火期间持续下压开关；val=每次修正下压量(0..100,12位域)；
 * sample=每 N 份触摸报文修正一次 1..8（1=每报文都修最跟手，8=最平滑） */
int  oplus_tp_cal_recoil(int enable, int val, int sample);

/* 【外包模式 2026-11-29】X/Y 位移决策整体外包给前端，内核纯执行：
 * enable=1 开始积分（每报文 offset+=rate）；enable=0 冻结（继续施加当前 offset
 * 防准星回弹，抬手自动清零）。rx/ry=每报文增量（12位域，-512..512，有符号）。
 * flags：bit0=不钳制（允许上报值越出 absinfo 边界）；bit1=立即清零 offset。
 * 收到本命令后外包路径接管 hook（最后模式命令生效），TP_AIM 重新接管用 oplus_tp_cal_aim。 */
int  oplus_tp_cal_ext(int enable, int rx, int ry, int flags);
