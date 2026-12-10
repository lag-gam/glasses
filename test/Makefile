APP    = ../firmware/stm32/app
SHARED = ../shared
CFLAGS = -std=c11 -Wall -Wextra -Wno-unused-parameter -O1 -g -I$(APP) -I$(SHARED)

SRC = test_app.c $(APP)/app.c $(APP)/eye.c $(APP)/head.c $(SHARED)/proto.c
DEPS = $(SRC) $(wildcard $(APP)/*.h) $(SHARED)/proto.h

# Both gesture sets are tested, whatever CLICKS_ONLY is set to in config.h.
run: test_app test_clicks
	./test_app
	./test_clicks

test_app: $(DEPS)
	$(CC) $(CFLAGS) -DCLICKS_ONLY=0 -o $@ $(SRC) -lm

test_clicks: $(DEPS)
	$(CC) $(CFLAGS) -DCLICKS_ONLY=1 -o $@ $(SRC) -lm

clean:
	rm -rf test_app test_clicks *.dSYM

.PHONY: run clean
