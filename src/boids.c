#include "boids.h"

#include <math.h>
#include <string.h>

static const float tau = 6.28318530718f;

static Vec3 add(Vec3 first, Vec3 second)
{
    return (Vec3){first.x + second.x, first.y + second.y, first.z + second.z};
}

static Vec3 scale(Vec3 vector, float amount)
{
    return (Vec3){vector.x * amount, vector.y * amount, vector.z * amount};
}

static float length_squared(Vec3 vector)
{
    return vector.x * vector.x + vector.y * vector.y + vector.z * vector.z;
}

static Vec3 limit(Vec3 vector, float maximum)
{
    float squared = length_squared(vector);
    return squared > maximum * maximum ? scale(vector, maximum / sqrtf(squared)) : vector;
}

static float random_unit(Flock *flock)
{
    uint32_t state = flock->random_state;
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    flock->random_state = state;
    return (float)(state >> 8) / 16777216.0f;
}

static void contain(float *coordinate, float *velocity, float extent)
{
    if (*coordinate <= 0.0f) {
        *coordinate = 0.0f;
        *velocity = fabsf(*velocity);
    } else if (*coordinate >= extent) {
        *coordinate = extent;
        *velocity = -fabsf(*velocity);
    }
}

Vec3 flock_displacement(Vec3 origin, Vec3 destination)
{
    return (Vec3){destination.x - origin.x, destination.y - origin.y, destination.z - origin.z};
}

static float wall_force(float position, float extent)
{
    float margin = fminf(160.0f, extent * 0.35f);
    if (position < margin) {
        return 300.0f * (1.0f - position / margin);
    }
    if (position > extent - margin) {
        return -300.0f * (1.0f - (extent - position) / margin);
    }
    return 0.0f;
}

static float wall_approach(float position, float velocity, float extent)
{
    if (fabsf(velocity) < 0.001f) {
        return 0.0f;
    }
    float margin = fminf(160.0f, extent * 0.35f);
    float distance = velocity < 0.0f ? position : extent - position;
    float predicted_distance = distance - fabsf(velocity) * 0.75f;
    return fmaxf(0.0f, fminf(1.0f, 1.0f - predicted_distance / margin));
}

static Vec3 steer(Vec3 direction, Vec3 velocity)
{
    float squared = length_squared(direction);
    if (squared < 0.0001f) {
        return (Vec3){0.0f, 0.0f, 0.0f};
    }
    Vec3 desired = scale(direction, BOIDS_CRUISE_SPEED / sqrtf(squared));
    return limit(add(desired, scale(velocity, -1.0f)), BOIDS_STEERING_FORCE);
}

void flock_set_count(Flock *flock, size_t count)
{
    if (count > BOIDS_MAX_COUNT) {
        count = BOIDS_MAX_COUNT;
    }
    for (size_t index = flock->count; index < count; ++index) {
        float angle = random_unit(flock) * tau;
        float vertical = random_unit(flock) * 2.0f - 1.0f;
        float horizontal = sqrtf(1.0f - vertical * vertical);
        float speed = BOIDS_CRUISE_SPEED * (0.8f + random_unit(flock) * 0.2f);
        flock->crows[index] = (Crow){
            .position = {random_unit(flock) * flock->width, random_unit(flock) * flock->height,
                         random_unit(flock) * flock->depth},
            .velocity = {cosf(angle) * horizontal * speed, vertical * speed,
                         sinf(angle) * horizontal * speed},
            .wing_phase = random_unit(flock) * tau,
            .size = 0.7f + random_unit(flock) * 0.6f,
        };
    }
    flock->count = count;
}

void flock_init(Flock *flock, size_t count, float width, float height, float depth, uint32_t seed)
{
    memset(flock, 0, sizeof(*flock));
    flock->width = fmaxf(width, 1.0f);
    flock->height = fmaxf(height, 1.0f);
    flock->depth = fmaxf(depth, 1.0f);
    flock->random_state = seed ? seed : 1;
    flock_set_count(flock, count);
}

void flock_resize(Flock *flock, float width, float height, float depth)
{
    float new_width = fmaxf(width, 1.0f);
    float new_height = fmaxf(height, 1.0f);
    float new_depth = fmaxf(depth, 1.0f);
    for (size_t index = 0; index < flock->count; ++index) {
        flock->crows[index].position.x *= new_width / flock->width;
        flock->crows[index].position.y *= new_height / flock->height;
        flock->crows[index].position.z *= new_depth / flock->depth;
    }
    flock->width = new_width;
    flock->height = new_height;
    flock->depth = new_depth;
}

void flock_step(Flock *flock, float seconds, Influence influence)
{
    if (!isfinite(seconds) || seconds <= 0.0f) {
        return;
    }
    seconds = fminf(seconds, 0.05f);
    Vec3 acceleration[BOIDS_MAX_COUNT];
    for (size_t index = 0; index < flock->count; ++index) {
        const Crow *crow = &flock->crows[index];
        Vec3 separation = {0};
        Vec3 alignment = {0};
        Vec3 cohesion = {0};
        size_t neighbors = 0;
        for (size_t other = 0; other < flock->count; ++other) {
            if (other == index) {
                continue;
            }
            Vec3 delta = flock_displacement(crow->position, flock->crows[other].position);
            float squared = length_squared(delta);
            if (squared < 150.0f * 150.0f) {
                alignment = add(alignment, flock->crows[other].velocity);
                cohesion = add(cohesion, delta);
                ++neighbors;
                if (squared < 26.0f * 26.0f) {
                    if (squared < 0.001f) {
                        delta = (Vec3){index < other ? 1.0f : -1.0f, 0.0f, 0.0f};
                        squared = 1.0f;
                    }
                    separation = add(separation, scale(delta, -1.0f / squared));
                }
            }
        }
        Vec3 force = scale(steer(separation, crow->velocity), 1.9f);
        if (neighbors) {
            force = add(force, scale(steer(scale(alignment, 1.0f / (float)neighbors), crow->velocity), 1.0f));
            force = add(force, scale(steer(scale(cohesion, 1.0f / (float)neighbors), crow->velocity), 0.65f));
        }
        float drift = sinf(flock->time * 0.55f + crow->wing_phase) * 9.0f;
        force = add(force, (Vec3){cosf(flock->time * 0.23f) * 5.0f, drift,
                     sinf(flock->time * 0.31f + crow->wing_phase) * 9.0f});
        if (influence.active) {
            Vec3 delta = flock_displacement(crow->position, influence.position);
            float squared = length_squared(delta);
            if (influence.attract || squared < 180.0f * 180.0f) {
                Vec3 direction = influence.attract ? delta : scale(delta, -1.0f);
                force = add(force, scale(steer(direction, crow->velocity), influence.attract ? 1.3f : 3.0f));
            }
        }
          float approach = fmaxf(wall_approach(crow->position.x, crow->velocity.x, flock->width),
                         fmaxf(wall_approach(crow->position.y, crow->velocity.y, flock->height),
                             wall_approach(crow->position.z, crow->velocity.z, flock->depth)));
          Vec3 predicted = add(crow->position, scale(crow->velocity, 0.75f));
          Vec3 avoidance = {wall_force(predicted.x, flock->width),
                      wall_force(predicted.y, flock->height),
                      wall_force(predicted.z, flock->depth)};
          force = add(scale(force, 1.0f - approach * 0.85f), avoidance);
          force = add(force, scale(crow->velocity, -approach * 1.8f));
          acceleration[index] = limit(force, 400.0f);
    }
    for (size_t index = 0; index < flock->count; ++index) {
        Crow *crow = &flock->crows[index];
        crow->velocity = limit(add(crow->velocity, scale(acceleration[index], seconds)), BOIDS_MAX_SPEED);
        float speed = sqrtf(length_squared(crow->velocity));
        if (speed < BOIDS_MIN_SPEED) {
            crow->velocity = speed > 0.001f ? scale(crow->velocity, BOIDS_MIN_SPEED / speed)
                                          : (Vec3){BOIDS_MIN_SPEED, 0.0f, 0.0f};
        }
        crow->position = add(crow->position, scale(crow->velocity, seconds));
        contain(&crow->position.x, &crow->velocity.x, flock->width);
        contain(&crow->position.y, &crow->velocity.y, flock->height);
        contain(&crow->position.z, &crow->velocity.z, flock->depth);
    }
    flock->time += seconds;
}