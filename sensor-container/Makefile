CC ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -I./shared

TARGET := sensor-container
SRCS := src/main.c

all: $(TARGET)

$(TARGET): $(SRCS) shared/shm_protocol.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lpthread -lm

clean:
	rm -f $(TARGET)
