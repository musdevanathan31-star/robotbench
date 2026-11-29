# SPIKE Prime models from LEGO's building instructions

The files in this folder are hand-made copies of the SPIKE Prime building instructions on education.lego.com, written in TDL. TDL is this repository's text format for LEGO models, and a TDL file lists each part and how it connects to the others.

Each instruction book is one file named `bookN.tdl.yaml`, and step N in that file is the same as step N in the book. When a model has more than one piece, `<model>.tdl.yaml` is the finished model. The PDFs and page pictures used for the copies are in `refs/spike-bi/`, which git ignores, so they aren't in the repository. `instruction-pdfs.txt` lists the PDF links so you can download them again.

The lift arm from the Competition Ready unit is in `examples/fll/bioglow/lift-arm.tdl.yaml`.

## Accuracy of each model

Each finished model was compared with the pictures in its book. "Matches" means its parts are where the book shows them, and "Close" means it matches except for the things in the last column. "Rough" means the overall layout is right, but many of the hole choices are guesses. "Incomplete" means the copy stops partway through the book.

The "Validate errors" column counts the errors that `validate` reports. An overlap error means two parts take up the same space.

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
| Game Module | competition/game-module | Close | 0 | Top panel tilts about 37 degrees; two L-beam arms point back |
| Automate It | lessons/automate-it | Incomplete | 0 | Book 2 stops at step 24 of 58; no full model |
| Brain Game | lessons/brain-game | Close | 0 | Book 2 deck sits 10 studs up, not 7; motor position and eyes are estimates; tires left out |
| Break Dance | lessons/break-dance | Close | 0 | Leg link placed by pose; left arm hangs on one pin |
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
| Place Your Order | lessons/place-your-order | Close | 0 | Lower motor sits on two of four pins; marker and bricks placed by pose |
| Rain or Shine | lessons/rain-of-shine | Rough | 0 | Glasses turned a quarter turn and hang beside the feet; arm dish faces down |
| Repeat 5 Times | lessons/repeat-5-times | Rough | 0 | Base runs the wrong way; hub turned 90 degrees |
| Super Clean-Up | lessons/supercleaup | Matches | 0 | Ribbed hoses left out |
| Track Your Packages | lessons/track-your-packages | Close | 0 | Slider placed by pose; hub ports uncertain |
| Veggie Love | lessons/veggie-love | Close | 0 | Book 2 carriage and rack placed by pose; finished model doesn't line up with the book picture |
| What Is This? | lessons/what-is-this | Matches | 0 | None known |
| Wind Speed | lessons/wind-speed | Close | 0 | Book 2 hole choices unchecked; a stand-in joiner leaves the propeller shaft tilted about 30 degrees |

The folder names `keep-ti-safe`, `rain-of-shine` and `supercleaup` use LEGO's own spelling.

## Missing library features

Most of the differences in the table come from things the part library can't do yet. A part that's "placed by pose" is set at a fixed position in the file instead of being connected to the parts around it. The solver is the part of the program that works out how connected parts fit together and move, and it doesn't check placed parts.

- Bricks, plates, tiles and slopes stack using stud joints. Links with ball cups snap onto towballs, which are the small ball-shaped pegs on some parts. Antistuds are the spots on the bottom of a brick that grip the studs below it. A part still gets placed by pose, and `validate` gives warning W506, when its antistuds don't line up with the studs below it in the copy or when it rests on studs at only one edge.
- The belt wheel tire has no rim joint.
- The solver turns a part on a ball joint only around the ball's own axis. Because of that, a link between two towballs that sit at different heights along their axes can't close, and the Break Dance link is placed by pose for this reason.
- A 1 x 1 round tile sitting in the hole of a 2 x 2 round tile has no connector pair, so the Going the Distance pupils are placed by pose.
