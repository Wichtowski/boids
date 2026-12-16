#include "boids.h"

#include <SDL.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const int window_width = 1280;
static const int window_height = 800;
static const size_t point_count = 220;
static const uint32_t simulation_seed = 42;
static const float point_size = 4.0f;
static const float box_width = 900.0f;
static const float box_height = 600.0f;
static const float box_depth = 700.0f;
static const double simulation_step = 1.0 / 60.0;

typedef struct {
    float yaw;
    float pitch;
    float zoom;
    int width;
    int height;
} Camera;

typedef struct {
    float x;
    float y;
    float depth;
    float scale;
    size_t index;
} ProjectedPoint;

static float camera_distance(void)
{
    return sqrtf(box_width * box_width + box_height * box_height + box_depth * box_depth) * 1.5f;
}

static float focal_length(const Camera *camera)
{
    return (float)(camera->width < camera->height ? camera->width : camera->height) * 1.25f * camera->zoom;
}

static ProjectedPoint project(Vec3 position, const Camera *camera)
{
    float horizontal = position.x - box_width * 0.5f;
    float vertical = position.y - box_height * 0.5f;
    float depth = position.z - box_depth * 0.5f;
    float rotated_x = cosf(camera->yaw) * horizontal - sinf(camera->yaw) * depth;
    float rotated_z = sinf(camera->yaw) * horizontal + cosf(camera->yaw) * depth;
    float rotated_y = cosf(camera->pitch) * vertical - sinf(camera->pitch) * rotated_z;
    float camera_z = sinf(camera->pitch) * vertical + cosf(camera->pitch) * rotated_z + camera_distance();
    float perspective = focal_length(camera) / camera_z;
    return (ProjectedPoint){
        .x = (float)camera->width * 0.5f + rotated_x * perspective,
        .y = (float)camera->height * 0.5f - rotated_y * perspective,
        .depth = camera_z,
        .scale = camera_distance() / camera_z,
    };
}

static Vec3 mouse_target(float horizontal, float vertical, const Camera *camera)
{
    float factor = camera_distance() / focal_length(camera);
    float camera_x = (horizontal - (float)camera->width * 0.5f) * factor;
    float camera_y = ((float)camera->height * 0.5f - vertical) * factor;
    float world_y = camera_y * cosf(camera->pitch);
    float rotated_z = -camera_y * sinf(camera->pitch);
    Vec3 target = {
        box_width * 0.5f + cosf(camera->yaw) * camera_x + sinf(camera->yaw) * rotated_z,
        box_height * 0.5f + world_y,
        box_depth * 0.5f - sinf(camera->yaw) * camera_x + cosf(camera->yaw) * rotated_z,
    };
    target.x = fmaxf(0.0f, fminf(box_width, target.x));
    target.y = fmaxf(0.0f, fminf(box_height, target.y));
    target.z = fmaxf(0.0f, fminf(box_depth, target.z));
    return target;
}

static void draw_line(SDL_Renderer *renderer, Vec3 first, Vec3 second, const Camera *camera)
{
    ProjectedPoint start = project(first, camera);
    ProjectedPoint end = project(second, camera);
    SDL_RenderDrawLineF(renderer, start.x, start.y, end.x, end.y);
}

static void draw_box(SDL_Renderer *renderer, const Camera *camera)
{
    SDL_SetRenderDrawColor(renderer, 216, 224, 223, 255);
    for (int line = 0; line <= 10; ++line) {
        float fraction = (float)line / 10.0f;
        draw_line(renderer, (Vec3){box_width * fraction, 0, 0},
                  (Vec3){box_width * fraction, 0, box_depth}, camera);
        draw_line(renderer, (Vec3){0, 0, box_depth * fraction},
                  (Vec3){box_width, 0, box_depth * fraction}, camera);
    }
    Vec3 corners[8];
    for (int corner = 0; corner < 8; ++corner) {
        corners[corner] = (Vec3){corner & 1 ? box_width : 0,
                                corner & 2 ? box_height : 0,
                                corner & 4 ? box_depth : 0};
    }
    SDL_SetRenderDrawColor(renderer, 115, 137, 134, 255);
    for (int corner = 0; corner < 8; ++corner) {
        for (int axis = 1; axis <= 4; axis *= 2) {
            if (!(corner & axis)) {
                draw_line(renderer, corners[corner], corners[corner | axis], camera);
            }
        }
    }
}

static int compare_depth(const void *first, const void *second)
{
    const ProjectedPoint *first_point = first;
    const ProjectedPoint *second_point = second;
    return (first_point->depth < second_point->depth) - (first_point->depth > second_point->depth);
}

static int save_screenshot(SDL_Renderer *renderer, const char *path)
{
    int width;
    int height;
    if (SDL_GetRendererOutputSize(renderer, &width, &height) != 0) {
        return -1;
    }
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, width, height, 32, SDL_PIXELFORMAT_ARGB8888);
    if (!surface) {
        return -1;
    }
    int result = SDL_RenderReadPixels(renderer, NULL, surface->format->format, surface->pixels, surface->pitch);
    if (result == 0) {
        result = SDL_SaveBMP(surface, path);
    }
    SDL_FreeSurface(surface);
    return result;
}

static int parse_options(int argc, char **argv, unsigned long *frames, const char **screenshot)
{
    for (int index = 1; index < argc; ++index) {
        if (strcmp(argv[index], "--help") == 0) {
              puts("3D Point Flock\nUsage: crow_flock [--frames N] [--screenshot image.bmp]\n"
                 "Space: pause | R: reset | F: fullscreen | V: velocity vectors\n"
                 "Left-mouse drag / arrow keys: orbit | Scroll: zoom | C: reset camera\n"
                 "Shift + left mouse: attract | Hold right mouse: repel | Esc: exit\n"
                 "Simulation settings are hardcoded in the source.");
            return 1;
        }
        if (index + 1 >= argc) {
            return -1;
        }
        if (strcmp(argv[index], "--screenshot") == 0) {
            *screenshot = argv[++index];
        } else if (strcmp(argv[index], "--frames") == 0) {
            const char *text = argv[++index];
            char *end;
            errno = 0;
            unsigned long value = strtoul(text, &end, 10);
            if (errno || !text[0] || text[0] == '-' || *end || value == 0) {
                return -1;
            }
            *frames = value;
        } else {
            return -1;
        }
    }
    if (*screenshot && !*frames) {
        *frames = 1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    unsigned long frames = 0;
    const char *screenshot = NULL;
    int parsed = parse_options(argc, argv, &frames, &screenshot);
    if (parsed != 0) {
        if (parsed < 0) {
            fputs("Invalid arguments. Run with --help for usage.\n", stderr);
        }
        return parsed < 0 ? EXIT_FAILURE : EXIT_SUCCESS;
    }
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        fprintf(stderr, "SDL initialization failed: %s\n", SDL_GetError());
        return EXIT_FAILURE;
    }
    SDL_Window *window = SDL_CreateWindow("3D Point Flock", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                          window_width, window_height,
                                          SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    SDL_Renderer *renderer = window ? SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC) : NULL;
    if (window && !renderer) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }
    if (!renderer) {
        fprintf(stderr, "Cannot create graphics window: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return EXIT_FAILURE;
    }
    SDL_SetWindowMinimumSize(window, 320, 240);
    SDL_RenderSetLogicalSize(renderer, window_width, window_height);
    Flock flock;
    flock_init(&flock, point_count, box_width, box_height, box_depth, simulation_seed);
    Camera camera = {0.65f, -0.35f, 1.0f, window_width, window_height};
    bool running = true;
    bool paused = false;
    bool vectors = false;
    bool fullscreen = false;
    unsigned long frame = 0;
    Uint64 previous = SDL_GetPerformanceCounter();
    double accumulator = 0.0;
    int result = EXIT_SUCCESS;
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
                camera.width = event.window.data1 > 0 ? event.window.data1 : 1;
                camera.height = event.window.data2 > 0 ? event.window.data2 : 1;
                SDL_RenderSetLogicalSize(renderer, camera.width, camera.height);
            } else if (event.type == SDL_MOUSEMOTION &&
                       (event.motion.state & (SDL_BUTTON_LMASK | SDL_BUTTON_MMASK)) &&
                       !(SDL_GetModState() & KMOD_SHIFT)) {
                camera.yaw += (float)event.motion.xrel * 0.008f;
                camera.pitch = fmaxf(-1.2f, fminf(1.2f, camera.pitch + (float)event.motion.yrel * 0.008f));
            } else if (event.type == SDL_MOUSEWHEEL) {
                float scroll = (float)event.wheel.y * (event.wheel.direction == SDL_MOUSEWHEEL_FLIPPED ? -1.0f : 1.0f);
                camera.zoom = fmaxf(0.6f, fminf(1.8f, camera.zoom + scroll * 0.1f));
            } else if (event.type == SDL_KEYDOWN && !event.key.repeat) {
                switch (event.key.keysym.sym) {
                case SDLK_ESCAPE: running = false; break;
                case SDLK_SPACE: paused = !paused; break;
                case SDLK_r: flock_init(&flock, point_count, box_width, box_height, box_depth, simulation_seed); break;
                case SDLK_c:
                    camera.yaw = 0.65f;
                    camera.pitch = -0.35f;
                    camera.zoom = 1.0f;
                    break;
                case SDLK_v: vectors = !vectors; break;
                case SDLK_f:
                    if (SDL_SetWindowFullscreen(window, fullscreen ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP) == 0) {
                        fullscreen = !fullscreen;
                    }
                    break;
                default: break;
                }
            }
        }
        Uint64 now = SDL_GetPerformanceCounter();
        double elapsed = (double)(now - previous) / (double)SDL_GetPerformanceFrequency();
        previous = now;
        const Uint8 *keys = SDL_GetKeyboardState(NULL);
        float orbit_step = (float)fmin(elapsed, 0.1) * 1.5f;
        camera.yaw += ((float)keys[SDL_SCANCODE_RIGHT] - (float)keys[SDL_SCANCODE_LEFT]) * orbit_step;
        camera.pitch += ((float)keys[SDL_SCANCODE_DOWN] - (float)keys[SDL_SCANCODE_UP]) * orbit_step;
        camera.pitch = fmaxf(-1.2f, fminf(1.2f, camera.pitch));
        int mouse_x;
        int mouse_y;
        Uint32 buttons = SDL_GetMouseState(&mouse_x, &mouse_y);
        float logical_x;
        float logical_y;
        SDL_RenderWindowToLogical(renderer, mouse_x, mouse_y, &logical_x, &logical_y);
        Influence influence = {
            .active = (SDL_GetWindowFlags(window) & SDL_WINDOW_MOUSE_FOCUS) &&
                      ((buttons & SDL_BUTTON_RMASK) ||
                       ((buttons & SDL_BUTTON_LMASK) && (SDL_GetModState() & KMOD_SHIFT))),
            .attract = !(buttons & SDL_BUTTON_RMASK),
            .position = mouse_target(logical_x, logical_y, &camera),
        };
        if (!paused) {
            accumulator += frames ? simulation_step : fmin(elapsed, 0.1);
            while (accumulator >= simulation_step) {
                flock_step(&flock, (float)simulation_step, influence);
                accumulator -= simulation_step;
            }
        } else {
            accumulator = 0.0;
        }
        SDL_SetRenderDrawColor(renderer, 245, 247, 248, 255);
        SDL_RenderClear(renderer);
        draw_box(renderer, &camera);
        ProjectedPoint points[BOIDS_MAX_COUNT];
        for (size_t index = 0; index < flock.count; ++index) {
            points[index] = project(flock.crows[index].position, &camera);
            points[index].index = index;
        }
        qsort(points, flock.count, sizeof(points[0]), compare_depth);
        for (size_t index = 0; index < flock.count; ++index) {
            ProjectedPoint point = points[index];
            float size = point_size * point.scale * camera.zoom;
            SDL_FRect rectangle = {point.x - size * 0.5f, point.y - size * 0.5f, size, size};
            float fade = fmaxf(0.0f, fminf(1.0f, (point.depth - camera_distance() + 700.0f) / 1400.0f));
            SDL_SetRenderDrawColor(renderer, (Uint8)(20 + fade * 85), (Uint8)(67 + fade * 70),
                                  (Uint8)(57 + fade * 75), 255);
            if (SDL_RenderFillRectF(renderer, &rectangle) != 0) {
                fprintf(stderr, "Point rendering failed: %s\n", SDL_GetError());
                result = EXIT_FAILURE;
                running = false;
                break;
            }
            if (vectors) {
                Crow boid = flock.crows[point.index];
                Vec3 tip = {boid.position.x + boid.velocity.x * 0.08f,
                            boid.position.y + boid.velocity.y * 0.08f,
                            boid.position.z + boid.velocity.z * 0.08f};
                SDL_SetRenderDrawColor(renderer, 173, 67, 53, 255);
                draw_line(renderer, boid.position, tip, &camera);
            }
        }
        if (influence.active) {
            ProjectedPoint target = project(influence.position, &camera);
            SDL_SetRenderDrawColor(renderer, influence.attract ? 38 : 173, influence.attract ? 128 : 67, 65, 255);
            SDL_RenderDrawLineF(renderer, target.x - 6, target.y, target.x + 6, target.y);
            SDL_RenderDrawLineF(renderer, target.x, target.y - 6, target.x, target.y + 6);
        }
        ++frame;
        if (frames && frame >= frames) {
            if (screenshot && save_screenshot(renderer, screenshot) != 0) {
                fprintf(stderr, "Screenshot failed: %s\n", SDL_GetError());
                result = EXIT_FAILURE;
            }
            running = false;
        }
        char title[128];
        snprintf(title, sizeof(title), "3D Point Flock | %zu points | %s", flock.count, paused ? "Paused" : "Flying");
        SDL_SetWindowTitle(window, title);
        SDL_RenderPresent(renderer);
        if (!frames && elapsed < simulation_step) {
            SDL_Delay((Uint32)((simulation_step - elapsed) * 1000.0));
        }
    }
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return result;
}