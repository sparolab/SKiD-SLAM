#!/usr/bin/env python3
"""commergepp_worker.py with wrong registrations put in: the error case of a replay (skid_replay --worker this file).

    SKID_REPLAY_INJECT=FILE.json skid_replay ... --worker core/tools/replay/inject_worker.py

FILE.json (make_injection.py): {"target": A, "source": B, "at": S, "holders": [A, B], "crosses":
[{"target_keyframe_id", "source_keyframe_id", "T"}, ...]}, T = A's keyframe <- B's keyframe. At the first keyframe
with stamp >= at, each worker whose own robot is in "holders" hands every cross to the server's hypothesis hook, the
place a region registration goes to: the level gate, the anchor-level (RSSI) gate, Commerge++'s pool and join rule and
the "cross" event for the SKiD PCM treat it as any other. The worker itself is not changed. Its log gets one
"replay_injected" event (stage: whether the pair had already joined in this worker, passed: whether every gate let
the crosses through). Tests only."""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "commergepp"))
import commergepp_worker  # noqa: E402

SCORE = 0.3     # the fit it claims (accepted from 0.08 on; every cross weighs alike in both back ends)


class InjectingWorker(commergepp_worker.Worker):
    def __init__(self, config, robots, out):
        super().__init__(config, robots, out)
        with open(os.environ["SKID_REPLAY_INJECT"]) as f:
            self.wrong = json.load(f)
        if self.robots[0] not in self.wrong["holders"]:
            self.wrong = None

    def keyframe(self, robot, stamp, payload):
        super().keyframe(robot, stamp, payload)
        w = self.wrong
        if w is None or stamp < w["at"]:
            return
        srv = self.srv
        a, b = (self.names[self.robots.index(w[k])] for k in ("target", "source"))
        if any(c["target_keyframe_id"] not in srv.side[a].X or c["source_keyframe_id"] not in srv.side[b].X
               for c in w["crosses"]):
            return              # not received yet
        self.wrong = None
        logged, first = len(srv.log), self.cross_id
        joined = a in srv.graph.joined and b in srv.graph.joined
        for c in w["crosses"]:
            srv._hypothesis(srv._cross(a, c["target_keyframe_id"], b, c["source_keyframe_id"], SCORE,
                                       np.array(c["T"], dtype=float)))
        srv._optimize()
        self.say("replay_injected", stamp=float(stamp), target_robot_id=w["target"], source_robot_id=w["source"],
                 stage="after_join" if joined else "before_join", cross_ids=list(range(first, self.cross_id)),
                 passed=self.cross_id - first == len(w["crosses"]))
        self.report(logged)


if __name__ == "__main__":
    commergepp_worker.Worker = InjectingWorker
    commergepp_worker.main()
