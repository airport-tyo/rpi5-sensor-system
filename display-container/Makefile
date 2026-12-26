# コンパイラとビルドオプション（C11 維持＋POSIX 拡張を有効化）
CC ?= gcc
CFLAGS ?= -std=c11 -D_POSIX_C_SOURCE=200809L -O2 -Wall -Wextra -I./shared

TARGET := display-container
SRCS := src/main.c

all: $(TARGET)

# 共有プロトコルヘッダの変更も再ビルド対象に含める
$(TARGET): $(SRCS) shared/shm_protocol.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lpthread
	
clean:
	rm -f $(TARGET)
