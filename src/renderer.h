#ifndef RENDERER_H
#define RENDERER_H

#include <SDL2/SDL.h>
#include <SDL2/SDL_image.h>
#include <SDL2/SDL_ttf.h>

/* ── Vehicle sprite scale ──────────────────────────────────────────────────
 * Sprites are auto-cropped to tight bounding boxes (no transparent padding).
 * Adjust this single constant to make ALL vehicles bigger or smaller.
 * 0.07 = 7% of the cropped pixel dimensions (e.g. bus 304px → ~21px wide). */
#define VEHICLE_SCALE 0.07f

typedef struct {
    SDL_Texture* grass;
    SDL_Texture* road_h;
    SDL_Texture* road_v;
    SDL_Texture* intersection;
    SDL_Texture* tree;
    SDL_Texture* pine_tree;
    SDL_Texture* round_tree;
    SDL_Texture* hut;
    SDL_Texture* bench;
    SDL_Texture* streetlight;
    SDL_Texture* ambulance;
    SDL_Texture* firetruck;
    SDL_Texture* bus;
    SDL_Texture* tractor;
    SDL_Texture* car_new;
    SDL_Texture* bike_new;
    SDL_Texture* clutter;
    SDL_Texture* static_map_tex;
    TTF_Font*    font_large;
    TTF_Font*    font_small;
} TextureCache;

extern SDL_Renderer* g_renderer;
extern TextureCache  g_tex;

int  init_renderer(SDL_Window* win);
void cleanup_renderer(void);

void render_tilemap(void);
void render_parking_lot(int lot_index, int x, int y);
void render_traffic_light(int inter_index, int x, int y);
void render_vehicle_at(int veh_index);
void render_hud(void);
void render_text(TTF_Font* f, const char* s, int x, int y, Uint8 r, Uint8 g, Uint8 b);

#endif
