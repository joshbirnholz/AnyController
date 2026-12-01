# Host tests (no PS5 SDK needed): make -C tests
CC      ?= cc
CFLAGS  += -std=gnu11 -Wall -Wextra -Werror -Wno-unused-parameter -O1 \
           -Istubs -I../include -I../include/controllers
SRCS     = test_host.c ../src/motion.c ../src/controllers/switch2_pro.c

.PHONY: run clean
run: test_host
	./test_host

test_host: $(SRCS) $(wildcard ../include/*.h ../include/*/*.h)
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm

clean:
	rm -f test_host
