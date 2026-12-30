#!/usr/bin/env bash
# ./skid on the host: the docker commands it would run, with a stand-in for docker (nothing is started).
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
cp -r "$root/skid" "$root/cli" "$t/" ; mkdir -p "$t/exploration/scripts/run" "$t/exploration/configs" "$t/ros1/config" "$t/ros2/config" "$t/home"
for v in ros1 ros2; do cp -r "$root/$v/config/params" "$t/$v/config/"; done; cp "$root"/exploration/configs/* "$t/exploration/configs/" 2>/dev/null || true
cp "$root/exploration/scripts/run/host_settings.sh" "$t/exploration/scripts/run/"
printf '#!/bin/bash\necho "stand-in for the simulator: $*"\n' > "$t/exploration/scripts/run/hercules_host.sh"
g() { git -C "$t" -c user.name=t -c user.email=t@localhost "$@"; }
printf 'bin/\nhome/\n' > "$t/.gitignore"; g init -q; g add -A; g commit -qm 1
mkdir -p "$t/bin"
# the stand-in: $LABEL is the commit in the image, OLD=1 a container of another image exists, $OWNER its label, NO_IMAGE=1 there is no image
cat > "$t/bin/docker" <<'D'
#!/bin/bash
case "$*" in
  "image inspect -f {{index"*) echo "${LABEL:-}" ;;
  "image inspect -f"*) echo sha256:new ;;
  "image inspect"*) [ -z "${NO_IMAGE:-}" ] ;;
  "inspect -f {{index"*) echo "${OWNER:-}" ;;
  "inspect -f"*) echo sha256:old ;;
  "ps "*) [ -z "${OLD:-}" ] || echo 1 ;;
esac
D
chmod +x "$t/bin/docker"
skid() { local words=$1; shift; env -i skid_in_container=0 PATH="$t/bin:$PATH" HOME="$t/home" "$@" bash "$t/skid" $words 2>&1 || true; }
has() { grep -qF -- "$2" <<< "$3" && echo "ok: $1" || { echo "FAIL: $1: $2 not in: $3"; fail=1; }; }
hasnt() { ! grep -qF -- "$2" <<< "$3" && echo "ok: $1" || { echo "FAIL: $1: $2 in: $3"; fail=1; }; }
h=$(g rev-parse HEAD); u=$(id -u)

# a scene and its settings
no=SKID"_NOT_THERE"   # not a known option
o=$(skid 'run campus --stop 60 --seed 3 SKID_INTRA_DESCRIPTOR=inlier --dry-run' SKID_MATCHER=inlier SKID_OUTPUTS="$t/home/o" "$no=1"); x=$(grep 'docker exec' <<< "$o")
has 'the scene is started' 'config:=campus' "$x"; has 'with its length' 'stop:=60' "$x"; has 'and its seed' 'seed:=3' "$x"
has 'a setting of the shell goes in' '-e SKID_MATCHER=inlier' "$x"; has 'and one of the command line' '-e SKID_INTRA_DESCRIPTOR=inlier' "$x"; has 'and is printed' 'setting of this run: SKID_MATCHER=inlier' "$o"
hasnt 'a folder of the host does not' SKID_OUTPUTS "$x"; hasnt 'an unknown name does not' "$no" "$x"; has 'and is named' "$no is not a setting" "$o"
has 'an unknown setting of the command line is an error' 'there is no setting' "$(skid "run campus $no=1 --dry-run")"
hasnt 'without settings nothing is added' ' -e ' "$(skid 'run mine --dry-run' | grep 'docker exec')"
for s in mine indoor tunnel; do has "$s" "config:=$s" "$(skid "run $s --dry-run")"; done
has 'town goes to the start of its simulator' 'stand-in for the simulator: town stop:=60 --dry-run' "$(skid 'run town --stop 60 --dry-run')"
has 'an unknown scene lists them all' 'campus mine indoor tunnel town city' "$(skid 'run nowhere')"
has 'a wrong length is refused' 'needs a whole number' "$(skid 'run campus --stop ten')"
for c in doctor setup run check eval options shell test; do has "help of $c" "skid $c" "$(skid "help $c")"; done
has 'an unknown command' 'unknown command' "$(skid fly)"; has 'nor a path' 'unknown command' "$(skid ../docker)"

# what is missing is said with the command that brings it, before anything is started
o=$(skid 'run campus' NO_IMAGE=1); has 'no image' './skid setup campus' "$o"; hasnt 'and nothing is started' '+ docker' "$o"
o=$(skid 'run mine' LABEL="$h"); has 'no ANYmal D' 'Type: ./skid setup mine' "$o"; hasnt 'and nothing is started either' '+ docker' "$o"

# a dataset
touch "$t/home/a.bag"; o=$(skid "run majang --bag $t/home/a.bag rviz:=false --dry-run")
has 'a dataset is mapped' 'config:=majang' "$o"; has 'with its bag' "$t/home:/data:ro" "$o"; has 'which is played' '/data/a.bag' "$o"; has 'in the mapping image' 'skid-slam:noetic' "$o"
has 'or in that of ROS 2' 'skid-slam:humble' "$(skid 'run majang --ros2 --dry-run')"; has 'a scene has no bag' 'belong to a dataset' "$(skid 'run campus --ros2')"

# an image or a container of another version
has 'an old image is named' 'NOTICE: the image' "$(skid 'run campus --dry-run' LABEL=0123abc)"; hasnt 'the image of this version is not' 'NOTICE: the image' "$(skid 'run campus --dry-run' LABEL="$h")"
has 'an old container is named' 'NOTICE: the container' "$(skid 'run campus --dry-run' LABEL="$h" OLD=1)"
notice() { local b; b=$(g rev-parse HEAD); mkdir -p "$(dirname "$t/$2")"; echo "# $2" >> "$t/$2"; g add -A; g commit -qm "$2"; skid "$1 --dry-run" LABEL="$b" | grep -E '^NOTE|^NOTICE: (changed|the image)' || true; }   # what the next commit alone makes it say
for f in exploration/docs/a.md exploration/envs/hercules/ros1/b.sh exploration/configs/town.env exploration/scripts/test/test_c.sh cli/help.sh; do hasnt "campus: no notice for $f" NOTICE "$(notice 'run campus' "$f")"; done
for f in exploration/configs/flow.env exploration/configs/campus.env exploration/scripts/run_scene.sh exploration/scripts/setup/fetch_assets.sh core.cpp; do has "campus: a notice for $f" "$f" "$(notice 'run campus' "$f")"; done
o=$(notice 'run campus' exploration/docker/Dockerfile.noetic); has 'the recipe alone: a note' 'NOTE: only the recipe' "$o"; hasnt 'and no call to build again' 'NOTICE: the image' "$o"
has 'a shell: every scene matters' exploration/configs/city.env "$(notice shell exploration/configs/city.env)"; h=$(g rev-parse HEAD)

# several people on one machine
o=$(skid 'run campus --dry-run' LABEL="$h" OLD=1 OWNER=4242); has "another user's container is named" 'belongs to somebody else' "$o"; hasnt 'and neither entered nor started' '+ docker' "$o"; hasnt 'nor called old' 'docker rm' "$o"
hasnt 'an own container is taken' 'belongs to somebody else' "$(skid 'run campus --dry-run' LABEL="$h" OLD=1 OWNER="$u")"
has 'the user number is in the name' "--name skid-exploration-$u --label skid.user=$u" "$(skid 'run campus --dry-run' LABEL="$h")"
for p in anna bert; do o=$(skid 'run campus --dry-run' LABEL="$h" SKID_USER=$p); has "$p has a container of her or his own" "--name skid-exploration-$p --label skid.user=$p" "$o"; has 'and a folder for the results' "outputs_$p:/skidpp_outputs" "$o"; hasnt 'SKID_USER does not go into the run' '-e SKID_USER' "$o"; done
has "bert is kept out of anna's container" 'belongs to somebody else (anna)' "$(skid 'run campus --dry-run' LABEL="$h" OLD=1 OWNER=anna SKID_USER=bert SKID_CONTAINER=shared)"
hasnt 'no command removes a container without a condition' 'docker rm' "$(for w in OWNER= "OWNER=$u" OWNER=4242; do skid 'run campus --dry-run' LABEL="$h" OLD=1 "$w"; done | grep -v 'If it is yours' || true)"
for p in SKID_USER= SKID_USER=anna; do o=$(skid 'run campus --dry-run' LABEL="$h" OLD=1 OWNER= SKID_CONTAINER=by_hand "$p"); x=$(grep '^+' <<< "$o")   # made by hand, without a label
has "an explicit name is used ($p)" '+ docker exec by_hand bash -ic' "$x"; hasnt 'and no new container is made' 'docker run' "$x"; hasnt 'nor is it refused' 'somebody else' "$o"; done
has 'a name with other signs is refused' 'letters, digits' "$(skid 'run campus --dry-run' SKID_USER='a b')"

# the image's user: a group number that the image has already, and root
printf '#!/bin/bash\n[ "$1" = -g ] && echo $G || echo $U\n' > "$t/bin/id"; chmod +x "$t/bin/id"
o=$(skid 'setup --dry-run' NO_IMAGE=1 U=1001 G=100); has 'a group number of the image is not used' 'HOST_UID=1001 --build-arg HOST_GID=1001' "$o"; has 'the files of the scene are fetched' 'fetch_assets.sh anymal_d' "$o"
has 'any other is' 'HOST_UID=1001 --build-arg HOST_GID=1005' "$(skid 'setup --dry-run' NO_IMAGE=1 U=1001 G=1005)"; has 'root is told' 'as a normal user' "$(skid 'setup --dry-run' NO_IMAGE=1 U=0 G=0)"
o=$(skid 'setup mine --dry-run' U=1001 G=1005); hasnt 'an image that is there is not built again' 'buildx build' "$o"; has 'the mine needs its map too' 'fetch_assets.sh mine' "$o"
exit $fail
