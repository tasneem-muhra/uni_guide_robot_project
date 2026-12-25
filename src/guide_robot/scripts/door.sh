#!/usr/bin/env bash
# usage: door.sh close|open <name>
declare -A D=(
 [embedded]="-4 1 0"  [ai]="-4 -1 0"
 [neural]="0 1 0"     [networks]="0 -1 0"
 [reading]="4 1 0"    [hall10]="4 -1 0"
 [stairs]="6 0 1.5708"
)
W=six_rooms_building
if [[ -z "$2" || -z "${D[$2]}" ]]; then echo "usage: $0 close|open <${!D[*]}>"; exit 1; fi
read -r x y yaw <<< "${D[$2]}"
if [[ $1 == close ]]; then
  G='<geometry><box><size>1.2 0.08 1.2</size></box></geometry>'
  echo "<sdf version='1.9'><model name='door_$2'><static>true</static><link name='l'><collision name='c'>$G</collision><visual name='v'>$G<material><diffuse>0.55 0.35 0.2 1</diffuse></material></visual></link></model></sdf>" > /tmp/door_$2.sdf
  qz=$(python3 -c "import math;print(math.sin($yaw/2))"); qw=$(python3 -c "import math;print(math.cos($yaw/2))")
  gz service -s /world/$W/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
    --req "sdf_filename: \"/tmp/door_$2.sdf\", pose: {position: {x: $x, y: $y, z: 0.6}, orientation: {z: $qz, w: $qw}}"
elif [[ $1 == open ]]; then
  gz service -s /world/$W/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"door_$2\", type: MODEL"
else echo "use close or open"; exit 1; fi
