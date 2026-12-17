#!/usr/bin/env bash
X="${1:?x}"; Y="${2:?y}"; NAME="${3:-obstacle}"; SIZE="${4:-0.3}"
BOX="<box><size>$SIZE $SIZE 4</size></box>"
SDF="<sdf version='1.9'><model name='$NAME'><static>true</static><pose>$X $Y 1.5 0 0 0</pose><link name='link'><collision name='c'><geometry>$BOX</geometry></collision><visual name='v'><geometry>$BOX</geometry><material><diffuse>1 0 0 1</diffuse></material></visual></link></model></sdf>"
gz service -s /world/maze/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req "sdf: \"$SDF\""
