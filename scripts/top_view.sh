#!/usr/bin/env bash
gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean --timeout 3000 \
    --req 'pose: {position: {x: -2.5, y: 1.5, z: 23}, orientation: {x: -0.5, y: 0.5, z: 0.5, w: 0.5}}'
