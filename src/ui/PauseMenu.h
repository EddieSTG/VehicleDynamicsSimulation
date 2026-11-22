#pragma once

#include "game/Game.h"

namespace ui {

// The setup menu, shown while paused. Sliders change the car while it is still; the changes apply
// when you resume. Returns true when the player chooses Quit.
bool drawPauseMenu(game::Game& game);

}  // namespace ui
