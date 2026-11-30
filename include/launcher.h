/*
 * launcher.h — 投射臂（大型馬達 Output D）
 *
 * 預設機構：夾爪把球夾在投射臂的「杓子」上方，張開夾爪後球落在杓子裡，
 * 投射臂以最高速揮出 LAUNCH_ANGLE_DEG 後煞車，球被甩出去，再慢速回到原位。
 * 0 = 收回的原位（開機時往後轉到卡住來校正）。
 */
#ifndef LAUNCHER_H
#define LAUNCHER_H

int launcher_init(void);
int launcher_fire(int power_pct);    /* 只做揮臂 + 收回 */
int launcher_reload(void);           /* 收回原位 */
int launcher_shoot(int power_pct);   /* 完整流程：張開夾爪 → 等球落定 → 發射 → 收回 */

#endif
