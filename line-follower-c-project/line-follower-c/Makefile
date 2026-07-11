CC = gcc
CFLAGS = -Wall -Wextra -O2
LDFLAGS = -lpigpio -lpthread

all: line_follower

line_follower: line_follower.c
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -f line_follower

.PHONY: all clean
