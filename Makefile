# 用法：
#   make SIM=1               在筆電上編譯模擬版 → ./robot_sim
#   make                     在 EV3 上（或 ev3dev cross-compile docker）編譯真機版 → ./robot
#   make EV3DEV_C=/path/to/ev3dev-c CC=arm-linux-gnueabi-gcc   交叉編譯
#
# ev3dev-c 需先編好：cd ev3dev-c/source/ev3 && make   (產生 ev3dev-c/lib/libev3dev-c.a)

CC = gcc
CFLAGS  += -std=gnu11 -O2 -Wall -Wextra -Iinclude -pthread
LDLIBS  += -lm -pthread

SRC = src/common.c src/robot_state.c src/actuator.c src/sensors.c src/position.c \
      src/movement.c src/objects.c src/gripper.c src/launcher.c src/safety.c src/main.c
ifeq ($(SIM),1)
  SRC    += src/hal_sim.c
  TARGET  = robot_sim
  BUILD   = build/sim
else
  CC = arm-linux-gnueabi-gcc
  EV3DEV_C ?= ev3dev-c
  CFLAGS  += -I$(EV3DEV_C)/source/ev3
  LDLIBS  := $(EV3DEV_C)/lib/libev3dev-c.a $(LDLIBS)
  SRC     += src/hal_ev3.c
  TARGET   = robot
  BUILD    = build/ev3
endif

OBJ = $(SRC:src/%.c=$(BUILD)/%.o)

$(TARGET): $(OBJ)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/%.o: src/%.c include/*.h | $(BUILD)
	$(CC) $(CFLAGS) -c -o $@ $<

$(BUILD):
	mkdir -p $@

clean:
	rm -rf build robot robot_sim

.PHONY: clean
