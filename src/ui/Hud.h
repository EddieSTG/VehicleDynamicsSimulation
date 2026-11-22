#pragma once

#include "game/Game.h"
#include "imgui.h"
#include "ui/Scene3D.h"

namespace ui {

// Game-style overlay: speed, pedals, steering, G-meter, attitude, minimap, and per-corner status.
// Drawn on the foreground draw list, so it sits above the 3D scene.
void drawHud(ImDrawList* drawList, ImVec2 size, const game::Game& game, CameraMode camera, bool showMap);

}  // namespace ui
