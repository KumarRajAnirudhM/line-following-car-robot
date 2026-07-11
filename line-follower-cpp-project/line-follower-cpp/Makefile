CXX = g++
CXXFLAGS = -Wall -Wextra -O2 -std=c++17
LDFLAGS = -lpigpio -lpthread

all: line_follower

line_follower: LineFollower.cpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -f line_follower

.PHONY: all clean
