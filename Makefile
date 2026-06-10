CC := gcc
TARGET := traffic_system
SRC := $(wildcard src/*.c)
OBJ := $(SRC:.c=.o)

BASE_CFLAGS := -std=c11 -D_XOPEN_SOURCE=700 -D_DEFAULT_SOURCE -Wall -Wextra -pedantic
CFLAGS ?= $(BASE_CFLAGS) -O2 -g
LDLIBS := -lGL -lGLU -lglut -lm -lrt
CONFIG ?= config.txt

.PHONY: all clean run debug

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CC) $(CFLAGS) -o $@ $(OBJ) $(LDLIBS)

src/%.o: src/%.c src/types.h src/config.h src/ipc_common.h
	$(CC) $(CFLAGS) -c $< -o $@

run: $(TARGET)
	./$(TARGET) $(CONFIG)

debug:
	$(MAKE) clean
	$(MAKE) CFLAGS="$(BASE_CFLAGS) -O0 -g3 -DDEBUG" $(TARGET)

clean:
	rm -f $(TARGET) src/*.o events.log
