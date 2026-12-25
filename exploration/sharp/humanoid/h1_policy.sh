#!/usr/bin/env bash
# H1's published walking policy (NVIDIA Isaac Lab, Isaac-Velocity-Rough-H1-v0; NVIDIA's terms apply, not part of this
# repository) -> policies/h1_rough.pt, checked against the tested file. Both simulators' setup scripts call this.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
URL=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-H1-v0/checkpoint.pt
SHA=15710657f43b714ddfe249d1a56db1d27682fb7801101f88dbe5a6bf17898a88; F=policies/h1_rough.pt
echo "$SHA  $F" | sha256sum -c --status 2>/dev/null && exit 0
mkdir -p policies
curl -fL -o "$F.part" "$URL" || { echo "Could not download the H1 policy from $URL: the humanoids will not run; put the file at $PWD/$F and run setup again" >&2; exit 1; }
echo "$SHA  $F.part" | sha256sum -c --status || { rm -f "$F.part"; echo "$URL is not the tested policy (sha256 $SHA)" >&2; exit 1; }
mv "$F.part" "$F"
