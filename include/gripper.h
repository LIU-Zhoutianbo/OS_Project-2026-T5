/*
 * gripper.h — 夾爪（中型馬達 Output A；觸碰感測器已移到車尾，不再用來偵測夾持）
 *
 * 開機時 gripper_init() 會把夾爪往「開」的方向轉到底，把那個位置設為 0，
 * 之後 0 = 全開、GRIP_CLOSE_DEG = 全閉。
 * 是否夾到物體：看夾爪是不是「提早停住」（被物體擋住，沒到 GRIP_CLOSE_DEG）。
 */
#ifndef GRIPPER_H
#define GRIPPER_H

#include <stdbool.h>

int  gripper_init(void);
int  gripper_open(void);       /* 放下 / 張開 */
int  gripper_close(void);      /* 夾緊，結束後 HOLD 出力維持夾持 */
int  gripper_grab(void);       /* close + 檢查；沒夾到會自動張開，回傳 -1 */
bool gripper_has_ball(void);

#endif
