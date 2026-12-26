CC ?= gcc
CFLAGS ?= -std=c11 -D_POSIX_C_SOURCE=200809L -O2 -Wall -Wextra -I./shared

TARGET := sensor-container
SRCS := src/main.c

all: $(TARGET)

# shared/shm_protocol.h の変更も依存関係に含める
$(TARGET): $(SRCS) shared/shm_protocol.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lpthread -lm

clean:
	rm -f $(TARGET)
