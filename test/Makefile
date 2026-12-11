APP    = ../firmware/stm32/app
SHARED = ../shared
CFLAGS = -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -I$(APP) -I$(SHARED) -DPTR_LEFT_X=0.0f -DPTR_LEFT_Y=1.0f -DPTR_LEFT_Z=0.0f -DPTR_MODE=0

SRC = test_app.c $(APP)/app.c $(APP)/eye.c $(APP)/head.c $(SHARED)/proto.c

run: test_app test_mount
	./test_app
	./test_mount

test_mount: test_mount.c $(APP)/head.c $(wildcard $(APP)/*.h)
	$(CC) -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -I$(APP) -I$(SHARED) -o $@ test_mount.c $(APP)/head.c -lm

test_app: $(SRC) $(wildcard $(APP)/*.h) $(SHARED)/proto.h
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -f test_app test_mount

.PHONY: run clean
