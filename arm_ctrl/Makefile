CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=gnu11
LDLIBS  = -lpthread -lm

SRC = $(wildcard src/*.c)
HDR = $(wildcard src/*.h)

armctl: $(SRC) $(HDR)
	$(CC) $(CFLAGS) -o $@ $(SRC) $(LDLIBS)

clean:
	rm -f armctl

.PHONY: clean
