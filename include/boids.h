#ifndef BOIDS_H
#define BOIDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BOIDS_MAX_COUNT 512
#define BOIDS_MIN_SPEED 20.0f
#define BOIDS_MAX_SPEED 150.0f
#define BOIDS_CRUISE_SPEED 110.0f
#define BOIDS_STEERING_FORCE 90.0f

typedef struct {
    float x;
    float y;
    float z;
} Vec3;

typedef struct {
    Vec3 position;
    Vec3 velocity;
    float wing_phase;
    float size;
} Crow;

typedef struct {
    Crow crows[BOIDS_MAX_COUNT];
    size_t count;
    float width;
    float height;
    float depth;
    float time;
    uint32_t random_state;
} Flock;

typedef struct {
    bool active;
    bool attract;
    Vec3 position;
} Influence;

void flock_init(Flock *flock, size_t count, float width, float height, float depth, uint32_t seed);

void flock_set_count(Flock *flock, size_t count);

void flock_resize(Flock *flock, float width, float height, float depth);

void flock_step(Flock *flock, float seconds, Influence influence);

Vec3 flock_displacement(Vec3 origin, Vec3 destination);

#endif