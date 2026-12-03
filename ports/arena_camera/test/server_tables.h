#pragma once

// The tables of the services of the node, as config/arena_camera.toml has them (a request and a reply
// topic each): a parameter file of a test that starts the node needs them, a server without its table
// is refused.
inline constexpr const char* kServerTables =
    "[ports.inputs.set_binning_request]\ntopic = \"~/set_binning/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_binning_reply]\ntopic = \"~/set_binning/reply\"\n"
    "[ports.inputs.set_roi_request]\ntopic = \"~/set_roi/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_roi_reply]\ntopic = \"~/set_roi/reply\"\n"
    "[ports.inputs.set_exposure_request]\ntopic = \"~/set_exposure/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_exposure_reply]\ntopic = \"~/set_exposure/reply\"\n"
    "[ports.inputs.set_gain_request]\ntopic = \"~/set_gain/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_gain_reply]\ntopic = \"~/set_gain/reply\"\n"
    "[ports.inputs.set_gamma_request]\ntopic = \"~/set_gamma/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_gamma_reply]\ntopic = \"~/set_gamma/reply\"\n"
    "[ports.inputs.set_brightness_request]\ntopic = \"~/set_brightness/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_brightness_reply]\ntopic = \"~/set_brightness/reply\"\n"
    "[ports.inputs.set_sleeping_request]\ntopic = \"~/set_sleeping/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_sleeping_reply]\ntopic = \"~/set_sleeping/reply\"\n"
    "[ports.inputs.set_camera_info_request]\ntopic = \"~/set_camera_info/request\"\nsilence_ms = 500\n"
    "[ports.outputs.set_camera_info_reply]\ntopic = \"~/set_camera_info/reply\"\n";
