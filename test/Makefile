APP    = ../firmware/stm32/app
SHARED = ../shared
CFLAGS = -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -I$(APP) -I$(SHARED)

SRC = test_app.c $(APP)/app.c $(APP)/eye.c $(APP)/head.c $(SHARED)/proto.c

run: test_app
	./test_app

test_app: $(SRC) $(wildcard $(APP)/*.h) $(SHARED)/proto.h
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -f test_app

.PHONY: run clean
