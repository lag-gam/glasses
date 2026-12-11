APP    = ../firmware/stm32/app
SHARED = ../shared
CFLAGS = -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -I$(APP) -I$(SHARED)

SRC = test_app.c $(APP)/app.c $(APP)/eye.c $(APP)/head.c $(SHARED)/proto.c
DEPS = $(SRC) $(wildcard $(APP)/*.h) $(SHARED)/proto.h

# Every gesture set is tested, whatever GESTURES is set to in config.h.
run: test_clicks test_dragdrop test_app
	./test_clicks
	./test_dragdrop
	./test_app

test_clicks: $(DEPS)
	$(CC) $(CFLAGS) -DGESTURES=0 -o $@ $(SRC) -lm

test_dragdrop: $(DEPS)
	$(CC) $(CFLAGS) -DGESTURES=1 -o $@ $(SRC) -lm

test_app: $(DEPS)
	$(CC) $(CFLAGS) -DGESTURES=2 -o $@ $(SRC) -lm

clean:
	rm -rf test_app test_clicks test_dragdrop *.dSYM

.PHONY: run clean
