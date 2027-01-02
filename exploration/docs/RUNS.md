# Runs and what they show

[← exploration README](../README.md)

Seven runs of 1000 simulated seconds and one comparison of 24 shorter ones, made from 29 to 31 December 2026 with the
programs of the branch `skid-slam-pp` (commit `9380bc3`), which are merged into this one. The single-robot functions, the
drone's heights over objects and the check of registrations by contradicting points were on in all of them.

**They are not runs of the present state of this branch.** Since then the default of `SKID_RSSI_ADAPTIVE` has changed from
off to on, and CUTE takes unseen ground as free only for the first 2 m. The present state has had short starts only.

## Runs of 1000 s

| Scene, seed | `SKID_RSSI_ADAPTIVE` | Team whole | First auction | Registrations accepted (wrong), refused | Largest position error | Ground seen from above | Criteria failed |
|---|---|---|---|---|---|---|---|
| campus, 701 (1) | off | 290 s | 290 s | 44 (0), 1 | 0.38 m | 16,020 m² | none |
| campus, 701 | off | 266 s | 295 s | 77 (0), 4 | 0.26 m | 15,870 m² | none |
| campus, 701 | on | 200 s | 200 s | 54 (0), 4 | 0.23 m | 17,040 m² | none |
| mine, 701 (1) | off | 276 s | 284 s | 48 (0), 35 | 0.23 m | 4,060 m² | none |
| mine, 701 | on | 255 s | 255 s | 71 (0), 23 | 0.19 m | 4,080 m² | none |
| town, 911 | off | 455 s | 469 s | 34 (0), 11 | 0.42 m | 17,200 m² | none |
| city, 922 | off | 656 s | 657 s | 51 (0), 0 | 0.36 m | 17,400 m² | line 12: the drone stood 21 s with a region (limit 20 s) |

(1) With a slightly earlier version: a few corrections of the ART adapter, and on the campus of the drone's paths over sloping
ground, were missing.

- *Wrong* means 2 m or more off by the true poses. The criteria are the [14 lines](../evaluation/README.md). In city line 7
  says no as well, which is [an error of the evaluation](KNOWN_ISSUES.md#city-line-7-says-that-a-robot-is-off-the-floor).
- One run each. Two runs with the same seed differ, so the table does not show that a setting is better. In both pairs
  with the setting on and off the difference came from elsewhere or its origin is open.

## Does `SKID_RSSI_ADAPTIVE` bring the team together? (city, 24 runs)

**Yes: within 600 s the whole team was joined in 10 of 12 runs with it and in 1 of 12 without it** (Fisher's exact test,
two-sided, p = 0.001).

The question, the number of runs and the test were fixed before the first run, and the result was judged once, at the
end. Each seed ran once with each value, everything else the same; which one came first changed from seed to seed. A run
ended 40 s after the team was whole, at the latest at 640 s. All 24 runs were valid: no dead program, no delay of 0.5 s.

Time at which the whole team was joined ("-": not by the end of the run):

| Seed | off | on |
|---|---|---|
| 923 | - | 547 s |
| 924 | - | 431 s |
| 925 | - | 437 s |
| 926 | - | 514 s |
| 927 | 555 s | - |
| 928 | - | 303 s |
| 929 | - | 301 s |
| 930 | - | - |
| 931 | - | 494 s |
| 932 | 638 s | 374 s |
| 933 | 635 s | 465 s |
| 934 | - | 471 s |

- **The Husky makes the difference.** Go2 and drone were at the anchor after 180 to 300 s in every run. Without the setting
  the Husky never came within 20 m of it in 8 of 12 runs and ended 30 to 76 m away; in the other four it came after
  538 to 645 s. With it, it came in all 12, after 270 to 528 s.
- **The two misses with it (927, 930) have another cause:** the robots were all there, but the Go2's map was
  [tilted](KNOWN_ISSUES.md#town-city-the-go2s-map-is-slightly-tilted-from-its-first-steps), and the level gate refused every
  registration with it.
- **Nothing went wrong on the way:** no contact with a wall or an object, no fall, and none of the 528 registrations was
  wrong (0.55 m off at most). In 8 runs line 7 says no, each time by the error of the evaluation named above.
- **Not shown:** whether the team explores more after it has met, and whether the same holds in the other scenes.
