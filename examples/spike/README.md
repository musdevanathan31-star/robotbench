# SPIKE Prime models from LEGO's building instructions

These TDL files are transcriptions of the SPIKE Prime building instructions on
education.lego.com. Each book is one file (`bookN.tdl.yaml`) with TDL step N equal to book
step N, and `<model>.tdl.yaml` is the finished model where a model has more than one piece.
The PDFs and page images used for the transcriptions are in `refs/spike-bi/`, which git
ignores. `instruction-pdfs.txt` lists the PDF links for downloading them again.

The lift arm from the Competition Ready unit is in `examples/fll/bioglow/lift-arm.tdl.yaml`.

## How close each model is to its book

"Matches" means the finished model was compared with the book's pictures and the parts are
where the book shows them. "Close" means it matches apart from the items listed. "Rough"
means the overall layout is right but many hole choices are estimates.

| Model | Folder | Matches the book | Validate errors | Known differences |
|---|---|---|---|---|
| Advanced Driving Base | advanced-driving-base | Matches | 0 | None known |
| Driving Base | competition/driving-base | Matches | 0 | None known |
| Driving Base with color sensor | competition/driving-base-with-color-sensor | Matches | 0 | None known |
| Driving Base tools and accessories | competition/driving-base-tools-accessories | Close | 0 | Stand steps 36 to 39 read from small pictures |
| Markers | competition/markers | Matches | 0 | None known |
| Crates | competition/crates | Matches | 4 overlaps | Overlaps are false: a pin tip sits in an axle hole |
| Hopper | competition/hopper | Matches | 0 | One cable clip position is approximate |
| Dozer | competition/dozer | Close | 6 overlaps | Gear stack in steps 5 to 7 and blade beam holes in step 25 don't fit our parts |
| Line Module | competition/line-module | Matches | 0 | None known |
| Game Module | competition/game-module | Close | 1 overlap | Overlap is the pinion on the rack. Top panel tilts about 37 degrees; two L-beam arms point back |
| Automate It | lessons/automate-it | Incomplete | 0 | Book 2 stops at step 24 of 58; no full model |
| Brain Game | lessons/brain-game | Close | 0 | Book 2 deck sits 10 studs up, not 7; motor position and eyes are estimates; tires left out |
| Break Dance | lessons/break-dance | Close | 3 (E401) | Books 1 and 2 close. In the finished model one loop doesn't close, even with 16,602 solver evaluations. Leg link placed by pose; left arm hangs on one pin |
| Broken | lessons/broken | Close | 2 overlaps | Base L-beam hits the side arm block; rubber band not modeled |
| Coach | lessons/coach | Close | 0 | Eye tiles not modeled; eyebrow angles approximate |
| Design for Someone | lessons/design-for-someone | Matches | 0 | None known |
| Goal | lessons/goal | Matches | 0 | Book 2 bricks placed by pose |
| Going the Distance | lessons/going-the-distance | Matches | 0 | Pupils placed by pose |
| Help | lessons/help | Close | 2 overlaps | Hub edges cut 0.4 studs into the curved panels |
| Ideas, the LEGO Way | lessons/ideas-the-lego-way | Close | 0 | Bird stands on one plate; one brick stacked instead of lying on the body; eye tiles not modeled |
| Keep It Really Safe | lessons/keep-it-really-safe | Incomplete | 0 | Book 2 stops at step 37 of 52; roof sits 1 stud high |
| Keep It Safe | lessons/keep-ti-safe | Close | 0 | Lid sits on the door axle only |
| Out of Order | lessons/out-of-order | Rough | 0 | Top matches; most positions underneath are estimates |
| Pass the Brick | lessons/pass-the-brick | Close | 0 | Gripper hole choices are best guesses |
| Place Your Order | lessons/place-your-order | Close | 1 (E402) | Lower motor sits on two of four pins; marker and bricks placed by pose |
| Rain or Shine | lessons/rain-of-shine | Rough | 0 | Glasses turned a quarter turn and hang beside the feet; arm dish faces down |
| Repeat 5 Times | lessons/repeat-5-times | Rough | 2 (E402) | Base runs the wrong way; hub turned 90 degrees |
| Super Clean-Up | lessons/supercleaup | Matches | 0 | Ribbed hoses left out |
| Track Your Packages | lessons/track-your-packages | Close | 0 | Slider placed by pose; hub ports uncertain |
| Veggie Love | lessons/veggie-love | Close | 0 | Book 2 carriage and rack placed by pose; finished model doesn't line up with the book picture |
| What Is This? | lessons/what-is-this | Matches | 0 | None known |
| Wind Speed | lessons/wind-speed | Close | 0 | Book 2 hole choices unchecked; a stand-in joiner leaves the propeller shaft tilted about 30 degrees |

LEGO's folder names keep their spelling: `keep-ti-safe`, `rain-of-shine` and `supercleaup`.

## Library gaps behind most differences

- Bricks, plates, tiles and slopes stack with stud joints, and links with ball cups snap onto
  towballs. A part is still placed by pose (warning W506) when its antistuds don't line up
  with the studs below it in the transcription, or when it rests on studs at one edge only.
  The solver doesn't check placed parts.
- The rack is not a gear, so a pinion meshing with it reports an overlap.
- Two bricks stacked on one axle report E302, because each brick's axle hole is longer than
  the brick is tall.
- E402 checks each motor alone, so two motors that drive one part together are reported as
  locked.
- The belt wheel tire has no rim joint.
- The solver turns a part on a ball joint only about the ball's axis, so a link between two
  towballs that sit at different heights along their axes can't close. The Break Dance link
  is placed by pose for this reason.
- A 1 x 1 round tile seated in the hole of a 2 x 2 round tile has no connector pair, so the
  Going the Distance pupils are placed by pose.
