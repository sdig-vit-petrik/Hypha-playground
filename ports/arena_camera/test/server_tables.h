#pragma once

// The tables of the services of the node, as config/arena_camera.toml has them: a parameter file of
// a test that starts the node needs them, a server without its table is refused.
inline constexpr const char* kServerTables =
    "[ports.servers.set_binning]\nservice = \"~/set_binning\"\n"
    "[ports.servers.set_roi]\nservice = \"~/set_roi\"\n"
    "[ports.servers.set_exposure]\nservice = \"~/set_exposure\"\n"
    "[ports.servers.set_gain]\nservice = \"~/set_gain\"\n"
    "[ports.servers.set_gamma]\nservice = \"~/set_gamma\"\n"
    "[ports.servers.set_brightness]\nservice = \"~/set_brightness\"\n"
    "[ports.servers.set_sleeping]\nservice = \"~/set_sleeping\"\n"
    "[ports.servers.set_camera_info]\nservice = \"~/set_camera_info\"\n";
