# Walk-through gaps

Each package keeps its own section with what is done and what is left.

## matchtests

Branch `gaps/matchtests`. Files: `studio/match.py`, `matchrun.py`, `match_tab.py`,
`tests_tab.py`, `testing/` (test files, attachments, start point), `web/match.*`, `web/tests.*`,
and the Match and Tests sections of `index.html` (plus one "Make a test" item in the Program
tab's More menu).

### Done

- Match result conditions are one plain sentence each, made from the condition and the field
  state at the end of the match (`match.explain`, `match.explain_missions`): "The spider
  habitat didn't move.", "The app can't tell where the flag is yet.", "The cane didn't move
  far enough.", "No seeds found.", "The support tie isn't around the post." The page shows
  `said` in place of the scoring engine's measured value. A mission zeroed for touching
  equipment says "your robot or an attachment is touching it".
- Result details line: "BIOGLOW 2026-27, tree not taped, models set up exactly, no random
  changes". A first touch at 0.0 s reads "Started touching the wall." Referee and loose-piece
  notes say "the app" in place of "the simulation".
- Plan rows show "Program M01, M01 drone survey attachment". After a match, a launch that
  ended outside home shows "This program doesn't drive back home." and one that started
  partly outside its launch area shows "This start is outside the launch area." The flags
  are saved in the plan (`ends_away`, `starts_outside`) and cleared when the start position
  changes.
- Match setup uses "Attachments waiting in home", "Docks" (Mine, City, Farm), "Mission models:
  Set up exactly / Set up a little off", "Field", "All attachments fit in one launch area".
  Both lists fold, with a one-line summary, and start folded on screens under 600 px tall, so
  every setting shows at 1093x520 without scrolling. "Waiting for the simulation" reads
  "Getting the run ready".
- Tests tab: "New test" and the Program tab's "Make a test" make a test from a start position
  (robot, attachments with their mount statements, program, start at the wheels' midpoint,
  "M01 scores at least 10", 10 runs, Practice table). The setup form edits the name, start
  position, mission and points, runs and random changes (the same Random changes panel as
  Match). The Run button gives the count and an estimate from the last report.
- Test runs mount the attachments (`testing.world.model_file`) and place the robot by the
  drive wheels' midpoint (`start.point: wheels`), as the Program tab does, so a test starts
  where the start position puts the robot.
- Clicking a run lists each check with pass or fail and its value, where the robot ended in
  cm, and the run's random changes. "Watch this run" plays it in the Program tab with the
  same drawn values (`tests_tab.TestReplayRun`), and the score box names the run and its
  changes.
- Report: per-check lines "M01 scores at least 10: 0 of 2 runs", the end-position plot on the
  mat image (start square, filled dot for a pass, cross for a fail, click a mark to see the
  run), "Find what breaks it" with each change's five runs, and "Dusty mat and Bumpy mat
  don't do anything yet." The status counts "the perfect run and 2 random runs"; no folder
  paths. Deleting a test moves it to .trash, and a new test never reuses the name of one
  with reports.

### Left

- The 1366 and 1093 screenshots are in the session's `gaps-shots/matchtests` folder.
- A saved match result from before this change still shows no plain sentence (it has no
  `said`); a new match has them.
- Rule notes from environment.yaml ("Equipment can be stored in the areas left and right of
  the mat") use the rulebook word "equipment". They belong to the environment files.
- Test runs use the environment's default docks and no mat image for color sensors; the
  Program tab uses the project's docks and the mat image. Line-following tests need the mat.
- Test runs use the test runner's physics settings (`Realism` with tire grip 0.85), the
  Program tab replay uses its own. A replay can end a few mm from the test's end position.

### Physics problems seen (not fixed here)

- M01 from "M01 push bar": in the Program tab, a match and the test, the robot gets stuck
  against the M01 survey stand at 4.6 s. The Program tab and the test score only M10 (20).
  In one match M01 scored 20 in launch 2. "M01 push bar tight" exists for this start.
