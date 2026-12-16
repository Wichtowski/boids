.PHONY: all run test clean

all: build/crow_flock

build:
	mkdir -p build

build/crow_flock: src/main.c src/boids.c include/boids.h | build
	cc -Iinclude -I/usr/include/SDL2 -D_GNU_SOURCE=1 -D_REENTRANT -O2 -g -std=c11 -Wall -Wextra -Wpedantic src/main.c src/boids.c -o build/crow_flock -lSDL2 -lm

build/test_boids: tests/test_boids.c src/boids.c include/boids.h | build
	cc -Iinclude -O2 -g -std=c11 -Wall -Wextra -Wpedantic tests/test_boids.c src/boids.c -o build/test_boids -lm

test: build/test_boids
	./build/test_boids

run: build/crow_flock
	./build/crow_flock

clean:
	rm -rf build