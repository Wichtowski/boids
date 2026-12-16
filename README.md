# 3D Point Flock

A native C11 / SDL2 boids simulation rendered as moving points. Separation,
alignment, and cohesion steer the flock inside a bounded 3D box. Perspective
projection, depth shading, and a floor grid make its volume visible.
Points predict approaching walls, brake, and turn inward before contact;
boundary reflection remains as a containment fallback.

## Build and run

Requires a C compiler, Make, pkg-config, and SDL2 development headers (2.0.18 or newer).

```sh
cd boids
make run
```

Close any previously running window and rerun `make run` to see code changes.

## Hardcoded settings

Startup settings are at the top of `src/main.c`: 220 points, a 1280 x 800 window,
4-pixel depth-scaled dots, a 900 x 600 x 700 box, seed 42, and a 60 Hz simulation
step. Resizing the window changes the view, not the physical box.
Speed constants are in `include/boids.h`: minimum 20, cruise 110, and maximum
150 world units per second. The low minimum allows visible braking near walls.
Population, speed, and seed have no runtime configuration controls.

## Controls

- Space: pause or resume.
- R: restart with the same seed.
- F: toggle fullscreen.
- V: toggle velocity vectors.
- Hold left mouse button and drag: spin the box view.
- Arrow keys or middle-mouse drag: rotate the view.
- Mouse wheel: zoom.
- C: reset the camera.
- Shift + left mouse button: attract the flock to a point on the central viewing plane.
- Hold right mouse button: repel nearby points.
- Escape: quit.

## Verification

```sh
make test
SDL_VIDEODRIVER=dummy ./build/crow_flock --frames 120 --screenshot /tmp/points.bmp
```

`--frames` and `--screenshot` are capture/testing options, not simulation settings.
Tests cover 3D speed and position bounds, depth motion, all six walls, and
slowing and turning before wall contact.
