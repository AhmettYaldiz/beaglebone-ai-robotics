CC ?= gcc
AR ?= ar
CFLAGS ?= -O2 -g -Wall -Wextra -Wpedantic -std=c11 -D_XOPEN_SOURCE=700 -D_DEFAULT_SOURCE
CPPFLAGS ?= -Iinclude -Isrc
LDFLAGS ?=
LDLIBS ?=
LIB_SOURCES = src/robot.c src/hardware.c src/motors.c src/sonar.c src/encoders.c
LIB_OBJECTS = $(LIB_SOURCES:.c=.o)

.PHONY: all clean test
all: librobot.a robot_demo

librobot.a: $(LIB_OBJECTS)
	$(AR) rcs $@ $^

robot_demo: src/main.o librobot.a
	$(CC) $(LDFLAGS) src/main.o librobot.a $(LDLIBS) -o $@

%.o: %.c include/robot.h src/internal.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

tests/test_encoder_counter: tests/test_encoder_counter.c src/encoders.c include/robot.h src/internal.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -UNDEBUG -Dpoll=encoder_test_poll -Dclose=encoder_test_close \
		$(LDFLAGS) src/encoders.c tests/test_encoder_counter.c $(LDLIBS) -o $@

test: robot_demo tests/test_encoder_counter
	./tests/test_encoder_counter
	sh ./tests/test_cli.sh
	CC="$(CC)" CPPFLAGS="$(CPPFLAGS)" CFLAGS="$(CFLAGS)" LDFLAGS="$(LDFLAGS)" LDLIBS="$(LDLIBS)" sh ./tests/test_gpio_mapping.sh
	sh ./tests/test_motor_interlock.sh

clean:
	rm -f $(LIB_OBJECTS) src/main.o librobot.a robot_demo tests/test_encoder_counter
