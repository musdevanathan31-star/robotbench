# Eval baseline

The first baseline, run on November 24, 2026, passed 35 of the 40 tasks (88%).

## How it was run

The model under test was Claude Sonnet 5.5, run as four Claude Code agents with 10 tasks each. Each agent read the prompt pack (`robotbench prompt`) and could use the same tools the MCP server offers: `robotbench catalog show`, `validate`, `describe` and `render`. It had at most three rounds of fixes per task and no access to the library source, the tests, the examples or the checks. The answers are in `evals/answers/baseline/`, and the full scoring is in `evals/baseline.json`. To reproduce the score:

```
uv run robotbench eval score evals/answers/baseline
```

No Anthropic API key was available, so `robotbench eval run`, which calls the API directly, wasn't used. Scores from the two routes should be comparable but aren't identical, because the agents could render and look at images.

## Failures

| Task | What went wrong |
|---|---|
| worm-40-motor | A frame overlaps the gear-40 (E301). |
| parallelogram | 2 degrees of freedom instead of 1. |
| rigid-frame | 1 degree of freedom instead of 0. The beams meet at right angles, so each corner can take only one pin and the frame can shear. The task asks for something the parts can't do, so the task needs rewording. |
| geared-arm | The gear-8 and gear-24 are 7.35 studs apart instead of 2 (E203). |
| cross-block-frame | 2 degrees of freedom instead of 0. |

## What the agents struggled with

All four agents named the same problems:

- choosing gear stations that collide with a beam (E301, E302)
- finding motor and hub holes that line up with beams, since their holes sit 20 LDU apart in two directions
- picking hole pairs that aren't in line, which gives E401
- telling which way a sensor faces

## Checks that are too lenient

Several tasks passed without meeting every requirement in their text:

- `motor-speedup` and `motor-15to1` left the motor housing unfixed.
- `turntable` placed its parts instead of connecting them.
- `color-sensor-down` and `driving-base-sensors` don't prove the sensor faces down.
- `compact-15` doesn't check the 5 x 5 x 9 limit on the model as built.

Before the next run, add checks for a fixed housing, for every part being connected, and for sensor direction, and reword `rigid-frame` and `gear-pair-3to1`. Then record the new baseline here. Revert any change to TDL that lowers the pass rate.
