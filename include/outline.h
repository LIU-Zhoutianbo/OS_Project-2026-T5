/* outline.h — the robot outline from config.h as an array (fore, left) in mm */
#ifndef OUTLINE_H
#define OUTLINE_H

#include "config.h"

static const double ROBOT_OUTLINE[][2] = { ROBOT_OUTLINE_INIT };
#define ROBOT_OUTLINE_N ((int)(sizeof ROBOT_OUTLINE / sizeof ROBOT_OUTLINE[0]))

#endif
