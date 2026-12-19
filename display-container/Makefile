CC ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -I./shared

TARGET := display-container
SRCS := src/main.c

all: $(TARGET)

$(TARGET): $(SRCS) shared/shm_protocol.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lpthread

clean:
	rm -f $(TARGET)
