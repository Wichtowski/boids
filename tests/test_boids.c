#include "boids.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void test_displacement(void)
{
    Vec3 delta = flock_displacement((Vec3){2.0f, 4.0f, 6.0f}, (Vec3){998.0f, 796.0f, 594.0f});
    assert(fabsf(delta.x - 996.0f) < 0.001f);
    assert(fabsf(delta.y - 792.0f) < 0.001f);
    assert(fabsf(delta.z - 588.0f) < 0.001f);
}

static void test_determinism(void)
{
    Flock first;
    Flock second;
    flock_init(&first, 100, 1000.0f, 800.0f, 600.0f, 42);
    flock_init(&second, 100, 1000.0f, 800.0f, 600.0f, 42);
    for (int frame = 0; frame < 60; ++frame) {
        flock_step(&first, 1.0f / 60.0f, (Influence){0});
        flock_step(&second, 1.0f / 60.0f, (Influence){0});
    }
    assert(memcmp(&first, &second, sizeof(first)) == 0);
}

static void test_invariants(void)
{
    Flock flock;
    flock_init(&flock, BOIDS_MAX_COUNT, 900.0f, 600.0f, 700.0f, 7);
    float initial_depth = flock.crows[0].position.z;
    for (int frame = 0; frame < 600; ++frame) {
        Influence influence = {true, frame < 300, {450.0f, 300.0f, 350.0f}};
        flock_step(&flock, 1.0f / 60.0f, influence);
        for (size_t index = 0; index < flock.count; ++index) {
            Crow crow = flock.crows[index];
            float speed = sqrtf(crow.velocity.x * crow.velocity.x + crow.velocity.y * crow.velocity.y +
                                crow.velocity.z * crow.velocity.z);
            assert(isfinite(crow.position.x) && isfinite(crow.position.y) && isfinite(crow.position.z));
            assert(crow.position.x >= 0.0f && crow.position.x <= flock.width);
            assert(crow.position.y >= 0.0f && crow.position.y <= flock.height);
            assert(crow.position.z >= 0.0f && crow.position.z <= flock.depth);
            assert(speed >= BOIDS_MIN_SPEED - 0.001f && speed <= BOIDS_MAX_SPEED + 0.001f);
        }
    }
    assert(fabsf(flock.crows[0].position.z - initial_depth) > 0.1f);
    flock_resize(&flock, 320.0f, 240.0f, 200.0f);
    for (size_t index = 0; index < flock.count; ++index) {
        assert(flock.crows[index].position.x <= 320.0f);
        assert(flock.crows[index].position.y <= 240.0f);
        assert(flock.crows[index].position.z <= 200.0f);
    }
    flock_set_count(&flock, 10);
    assert(flock.count == 10);
    flock_set_count(&flock, BOIDS_MAX_COUNT + 100);
    assert(flock.count == BOIDS_MAX_COUNT);
    flock_step(&flock, NAN, (Influence){0});
    assert(isfinite(flock.time));
}

static void test_rules(void)
{
    Flock flock;
    flock_init(&flock, 2, 1000.0f, 800.0f, 600.0f, 1);
    flock.crows[0].position = (Vec3){400.0f, 400.0f, 300.0f};
    flock.crows[1].position = (Vec3){400.0f, 400.0f, 310.0f};
    flock.crows[0].velocity = flock.crows[1].velocity = (Vec3){0.0f, 285.0f, 0.0f};
    flock_step(&flock, 1.0f / 60.0f, (Influence){0});
    assert(flock.crows[0].velocity.z < 0.0f);
    assert(flock.crows[1].velocity.z > 0.0f);

    flock.crows[0].position = (Vec3){400.0f, 400.0f, 300.0f};
    flock.crows[1].position = (Vec3){460.0f, 400.0f, 300.0f};
    flock.crows[0].velocity = (Vec3){0.0f, 285.0f, 0.0f};
    flock.crows[1].velocity = (Vec3){285.0f, 0.0f, 0.0f};
    flock_step(&flock, 1.0f / 60.0f, (Influence){0});
    assert(flock.crows[0].velocity.x > 0.0f);
    assert(flock.crows[1].velocity.y > 0.0f);
}

static void test_walls(void)
{
    Vec3 positions[] = {{0, 300, 350}, {900, 300, 350}, {450, 0, 350},
                        {450, 600, 350}, {450, 300, 0}, {450, 300, 700}};
    Vec3 velocities[] = {{-285, 0, 0}, {285, 0, 0}, {0, -285, 0},
                         {0, 285, 0}, {0, 0, -285}, {0, 0, 285}};
    for (size_t face = 0; face < 6; ++face) {
        Flock flock;
        flock_init(&flock, 1, 900, 600, 700, 42);
        flock.crows[0].position = positions[face];
        flock.crows[0].velocity = velocities[face];
        flock_step(&flock, 0.05f, (Influence){0});
        Vec3 position = flock.crows[0].position;
        Vec3 velocity = flock.crows[0].velocity;
        assert(position.x >= 0 && position.x <= 900);
        assert(position.y >= 0 && position.y <= 600);
        assert(position.z >= 0 && position.z <= 700);
        float axis_velocity = face < 2 ? velocity.x : face < 4 ? velocity.y : velocity.z;
        assert(face % 2 == 0 ? axis_velocity > 0 : axis_velocity < 0);
    }
}

static void test_braking_before_walls(void)
{
    Vec3 positions[] = {{80, 300, 350}, {820, 300, 350}, {450, 80, 350},
                        {450, 520, 350}, {450, 300, 80}, {450, 300, 620}};
    Vec3 directions[] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0},
                         {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
    for (size_t face = 0; face < 6; ++face) {
        Flock flock;
        flock_init(&flock, 1, 900, 600, 700, 42);
        flock.crows[0].position = positions[face];
        flock.crows[0].velocity = (Vec3){directions[face].x * BOIDS_CRUISE_SPEED,
                                       directions[face].y * BOIDS_CRUISE_SPEED,
                                       directions[face].z * BOIDS_CRUISE_SPEED};
        flock_step(&flock, 1.0f / 60.0f, (Influence){0});
        Vec3 velocity = flock.crows[0].velocity;
        float speed = sqrtf(velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z);
        assert(speed < BOIDS_CRUISE_SPEED);
        bool turned = false;
        for (int frame = 0; frame < 240; ++frame) {
            flock_step(&flock, 1.0f / 60.0f, (Influence){0});
            Vec3 position = flock.crows[0].position;
            velocity = flock.crows[0].velocity;
            assert(position.x > 1 && position.x < 899);
            assert(position.y > 1 && position.y < 599);
            assert(position.z > 1 && position.z < 699);
            float toward_wall = velocity.x * directions[face].x + velocity.y * directions[face].y +
                                velocity.z * directions[face].z;
            if (toward_wall < 0) {
                turned = true;
                break;
            }
        }
        assert(turned);
    }
}

int main(void)
{
    test_displacement();
    test_determinism();
    test_invariants();
    test_rules();
    test_walls();
    test_braking_before_walls();
    puts("All boids tests passed.");
    return 0;
}