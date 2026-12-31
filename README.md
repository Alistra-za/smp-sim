# smp-sim

Tessalith (github.com/Alistra-za/Tessalith) has the physics of this program in its Meshes view, behind a build flag.

Runs Skyrim SMP hair and cloth without the game, with the same Bullet 3.25 as the plugin (FSMP, github.com/DaymareOn/hdtSMP64), and checks itself against recordings that the plugin makes.

Works today: hair and cloth straight from the mesh, the skeleton and the physics file, moving with an actor that stands, runs, turns or jumps, or that plays one of the game's animations; several pieces on one actor; wind; the places where skin comes through cloth; replaying a recording, one step at a time with a pass or fail, or many steps in a row; and pictures of both. It runs bones, every kind of constraint and collision. Not yet: contact with the world around the actor.

```
cargo build
target\debug\smp-sim run    hair.nif --skeleton skeleton_female.nif --pose skeleton_female.hkx --xml hair.xml --motion turn --picture out.png
target\debug\smp-sim run    skirt.nif --skeleton skeleton_female.nif --pose skeleton_female.hkx --xml skirt.xml --animation sneakmtidle.hkx --body body.nif --picture out.png
target\debug\smp-sim build  hair.nif --skeleton skeleton_female.nif --pose skeleton_female.hkx --xml hair.xml --against A2.json
target\debug\smp-sim check  A2.json
target\debug\smp-sim replay A2.json --nif hair.nif --picture out.png
```

`run` and `build` need what the game loads, from the mod that wins:

- the actor's skeleton `.nif`, and the `.hkx` of the same name. The plugin builds the joints in the rest pose of the `.hkx`, not in that of the `.nif`.
- the physics file. Without `--xml` the message says which one the mesh names.
- `--head-part NAME=PART.nif` for each mesh that the physics file names and this actor wears, the main one too when its name there isn't the mesh's own. Leave out those for another sex or race (such as `evgHairM_`, `evgHairMelf_`): the actor never wears them together, and they would push each other. The names are those of the head parts in the plugin file. A further mesh can bring bones of its own (bangs, ropes), and decides the order of bones. The notes list what isn't there.
- `--scale` for the actor's height: 1.03 for a Nord.
- `--patterns FOLDER` when the physics file uses a `<pattern>` that isn't in the file itself: the folder `SKSE\Plugins\hdtSkinnedMeshConfigs\patterns` of the mod that has it. Once for each mod; of two files with one name the later counts.

`<pattern>`, `<pattern-default>` and `<repeat>` are written out by the plugin's rules. Whatever the plugin refuses, and gives the piece no physics for, is an error with its line: a missing value, a misspelt one, a pattern that isn't there. A file in the `patterns` folder that is no proper XML, or that has a definition without a `<body>` or twice, takes the physics from every piece that uses patterns. A wrong `${name}`, `<repeat>` or `<pattern>` inside a `<body>` shows only where that pattern is used. The elf ears in the recordings come from a shared pattern, and what smp-sim makes of it is the same.

`build --against` compares every mass, joint place and setting with those in a recording, and every point, triangle and rule of the collision meshes. Joint places may differ by 0.02 units, and by more far from the world's middle, because the plugin builds them where the actor stood when the piece was put on. A recording holds no `linearBounce`, `angular-factor`, `restitution` or `rollingFriction` and `friction` only by contact, so none of those is compared. Where a collision mesh lies and the `margin-multiplier` are compared in the first step, if the mesh comes near another one there. Record at weight 0 or 100 and give the `_0` or `_1` mesh of that weight: the game blends the two, smp-sim doesn't.

`replay` lets the hair run on for many steps, with the forces and the contacts that the recording has. Its own collision is only in `run`. A recording doesn't hold the order in which the plugin shortens stiff springs with `limit-mode` hard: it doesn't say which joints stand in a `constraint-group`, and a change of clothes shuffles them. When such springs share a bone, `replay` may shorten them in another order and put the hair back too often. `run` does it right.

`check` exits with 0 when the recording agrees, 1 when it differs or proves nothing, 2 when it can't be read. `--json` gives the numbers. What it also tells:

- **never compared**: bones left out in every step, because their joints or what they touch are outside the recording. "Agrees" says nothing about them.
- **prove nothing**: bones that do the same without their joints.
- **only at another number of solver rounds**: the solver stops for a whole batch at once, and part of that batch can be missing here. Weaker proof than the rest: 4,606 of the 122,400 bone steps of the cloak E1.
- **only after a nudge**: at a joint's limit the last bit decides, and a recording doesn't hold it. A few are normal; more than one in 200 counts as a difference.

A recording doesn't hold a bone's `angular-factor`. Give it with `--angular-factor "BONE=1,0,1"` where the physics file sets one. It doesn't hold a linear bounce, a `restitution` or a `rollingFriction` either; those are taken as 0, so a recording of hair that uses them can differ.

## Collision

The plugin's own code finds the contacts: `vendor/fsmp` has its files unchanged, and `cpp/stand-ins` replaces the few types of the game they use. All 40,559 contacts in the recordings of 2026-12-30 are found again, to the last bit from the recorded points and within 0.006 units from the files alone.

- **What touches what**: the meshes that the hair's own physics file names, and those of the pieces that `--also` adds. What else the actor wears isn't there, nor is another actor. A mesh with a `disable-tag` is switched off as in the game.
- **A ponytail runs for 18 seconds within 0.01 units of the game**, over the shoulders and back. Without collision it is up to 24 units off.
- **A cloak doesn't, and can't.** It lies on the body in dozens of contacts, and the smallest difference grows. Which contact is solved first is chance in the game, because it uses several processor cores. So is the order of the joints after a change of clothes. Indoors (E1), two runs of smp-sim that begin one float step apart end up as far from each other as from the game. Outdoors (E2) the cloak's worst bone is 4 units off on average with smp-sim's wind, 5 with the game's own forces, and 19 without wind. Each single step does agree: that is what `check` compares.
- **Head parts with a face shape**: the game uses the mesh after RaceMenu's changes, smp-sim the one in the file.

- **Too wide a margin turns contact off.** The plugin gives up on two meshes when more than 6,024 pairs of their pieces come near each other. A body margin of 4 instead of 1 was enough for a cloak tried here: it sank into the body. smp-sim does the same.

`run` gives the same result every time. Its last column tells for how long each bone touched something.

The pictures also show a mesh's own collision shapes, such as a body or a ground plate, which the game hides, when they have a shader. A note names those that aren't drawn.

Read the numbers before the pictures: hair can look right and be wrong.

## Several pieces

`--also MESH.nif` puts another piece on the same actor, such as a cape over a skirt. The `--xml` and `--head-part` after it are its own; everything else holds for all. Give the pieces in the order they are put on.

```
target\debug\smp-sim run skirt.nif --xml skirt.xml --also cape.nif --xml cape.xml --skeleton skeleton_female.nif --pose skeleton_female.hkx --motion run --picture out.png
```

- **The notes tell which meshes of two pieces can touch, or that none can.** Look there first. They go by tags, `shared` and the like, so a `weight-threshold` can still keep two apart. Many files have `<shared>private</shared>` on their cloth, and that never touches another piece, in the game neither. The cloth of the cloak and of the skirt that this was tried with is made that way. To let two pieces touch, both meshes need `public` or `internal`, and tags that allow it on both sides.
- **Two outfits often bring the same body mesh** with a `disable-tag`. Only the one with the highest priority stays on, and none does when a mesh without a `disable-tag` has that word as its `tag`. The notes name those that are off. With equal priorities the game picks by chance; smp-sim takes the first one.
- **Bones of one name**: each piece has its own, as clothes do in the game. Two head parts would share the first one's there, and two that name the same physics file are one piece: give the second with `--head-part`. A note says when it happens.
- **Fast turns are jerky.** The plugin turns the player's physics by 10 radians a second at most, as its settings come and with the weapon put away. Every piece with physics checks that by itself, and each one after the first usually holds the turn back for a frame. In the recordings a fast turn stands still for 2 frames with 3 pieces, 3 with 4 and 6 with 7. smp-sim uses the plugin's arithmetic for it. Rounding decides whether it happens: in two turns of three here. In the game the body's own skin, ears and hair may each be one more piece than your run has.
- **`--body`** counts the cloth of all pieces, so skin under the cape counts as covered. Pictures show all pieces; `--json` has the `piece` of each bone. A mesh given with `--head-part` takes part in the physics only: it is neither drawn nor counted.

How far that is checked: the six pieces of recording E1 run together from their files, with the skeleton's movement from the recording. Each stays as near to the game as it does by itself: four within 0.04 units, the ears within 0.4 in the fast turn. Nothing can follow the cloak for long, so for that one the contacts are compared, from the recorded places in each step: they are between the same bones, all 26,792. In no recording do two pieces touch each other. In place of that a ponytail was split in two, the hair and the shoulders that it falls on: it stays within 0.01 units of the game, and is 25 units off when the two may not touch. Two moving pieces that push each other haven't been compared with the game.

## Animations and skin

- **`--animation CLIP.hkx`** plays an animation of the game over and over. The actor stands in the rest pose for a second and then goes into it within 0.3 seconds. The game's own clips are in `Skyrim - Animations.bsa`, under `meshes\actors\character\animations`: `female\mt_idle.hkx`, `sneakmtidle.hkx`, `idlesit_crosslegged.hkx`. Mods replace them, so take the file that wins, or the one that Open Animation Replacer picks.
- **`--speed UNITS`** takes the actor straight on, so many units a second. A clip that walks or runs does so on the spot, and cloth trails behind only when the actor moves. Try 80 for a walk, 370 for a run and 500 for a sprint.
- **`--body BODY.nif`** draws the body, and tells where its skin comes through the cloth. Give it once for each mesh that the cloth lies on: body, boots, hands. All of such a mesh counts as skin, boots too.
- **Cloth** is every skinned shape of the main mesh that the game shows. Shapes with a skin shader aren't cloth: many outfits bring their own body that way. The game shows that one instead of the naked body, so name the outfit's own mesh as `--body` then. Collision shapes aren't cloth either. A note names those that have a shader but alpha 0 or no texture, so give a new skirt its texture path before you test it.

Skin counts when cloth lies inside the body under it, up to 10 units deep, and no cloth is over it. Where the body is cut open behind, as in many outfits that bring their own, it is 5 units. A leg that has gone out through a slit doesn't count; an arm that hangs into a skirt from outside does. The text gives the average, the worst moment and the end, from the second second on, because the sudden change into the animation throws the cloth about; `--json` has about every tenth of a second from when the actor begins to move, at 1 s. A square unit is about 2 cm², and a palm about 40.

**Compare versions, don't trust single numbers.** The same skirt sneaking gave 239 to 330 square units on average at 45, 59, 60 and 75 frames a second: cloth that lies on a body in many places never settles the same way twice, in the game neither. The places stay the same. Run it at two or three values of `--fps` before you believe a small difference. Cloth that touches the inner side of a bare upper arm shows false spots on that arm, on its outer side too: about 20 square units walking, up to 80 sitting. They are named UpperarmTwist and are 6 to 8 units deep.

**Between 50 and 60 frames a second cloth trails a running body.** The plugin leaves out the end of such frames, and the body goes on without it: at 370 units a second by 0.6 units at 55 frames and 1.3 at 51. A skirt then shows more skin, 273 square units at 51 against 149 at 60 and 135 at 45. This follows from the plugin's code and hasn't been measured in the game.

What the game does and this doesn't: it blends one animation into another, moves breasts and buttocks by other physics, and has the ground.

## Wind

`--wind STRENGTH` lets it blow at full strength from the first moment on, and `--wind-from DEGREES` says from where: 0 from ahead, which is the default, 90 from the actor's right, 180 from behind. That is where the actor looks at the start; wind doesn't turn along.

- **How strong**: as in a weather, 0 to 1. The game's log of the recording day has 0.16, 0.31 and 0.55. Whoever changed `windStrength` in the plugin's settings from 2 multiplies: 4 there is twice the number here.
- **In the game less gets through.** The plugin looks upwind, and something nearer than its `distanceForMaxWind` takes part of the wind: 2,000 units as it ships, 4,000 in the recordings. There, near the hills of Riverwood, 10 to 94 % were left, mostly 15 to 30. `run` has open field, so it shows the worst case.
- **A bone's weight doesn't matter for how hard it is pushed.** So light bones fly and heavy ones hardly move. Wind is as strong as a bone's weight when its `mass` is about a fifth of the strength: 0.1 in a wind of 0.5. `wind-factor` in the physics file scales the push for a bone, `wind-twist` how much it turns it.
- **Gusts are the plugin's own**, and come at the same moments in every run with the same settings. Left out: every half second the plugin turns the wind by up to 5 degrees, by chance.

Checked with both recordings made outdoors. A recording has the wind only at its start, so its speed, its time and how much of it came through are worked out from the forces of all bones, for each frame. With those four numbers the force on every bone is right to 3 parts in 100,000, and its turn to 10. They also agree with the game's log, which has the speed and the share with two decimals. No recording has a `wind-twist` other than 1.

## Tests

`cargo test`. These need no files. More tests compare whole runs with the recordings of 2026-12-30; they need mods' files, so neither they nor the recordings are here.

## Springs

Things about the plugin that matter to anyone who writes physics files. The first was seen in FSMP 4.0.1 and in 4.2.0-dev-30e8653, those about `stiffspring-constraint` in the latter.

- **A spring can be too stiff to matter.** With `...StiffnessLimited` on, which is the default, Bullet holds the stiffness at the bodies' mass divided by 16 dt². For `linearStiffness` between a bone and one that follows the skeleton that is 225 times the bone's mass at 60 steps a second, and half of it between two equal moving bones. For `angularStiffness` the inertia about the joint takes the place of the mass: the bone's own plus mass times distance squared. Above that a higher number changes nothing, and at a higher frame rate the same number pulls harder.
- **A `stiffspring-constraint` pushes away from its resting length**, to the limit on the side where the bone already is. More `stiffness` only gets it there faster. Its `damping` adds to the movement too, except on a soft spring with little damping, where it brakes: below the moving mass times the solver rounds, divided by the steps a second. At 60 steps that is a quarter of the mass with the 16 rounds FSMP ships with, and half of it with 32.
- **Always give it `minDistanceFactor` and `maxDistanceFactor`, and different ones.** Left out, both are 1. When they are equal the spring throws the bone away with unlimited force, unless its `limit-mode` is `corrective` or `hard`.
- **Past its limits it holds nothing.** In the recording K3 a bone on such a spring fell 47,000 units in 18 seconds. 4.2.0-dev builds from 2026-12-28 on know a `limit-mode`: `corrective` keeps the bone at both limits; `hard` pulls it back after each frame, to 1.5 % past the longest length, and does nothing at the shortest. Releases up to 4.1.1 and the 4.2.0 betas skip that setting with a warning, and the bone falls.
- **For a spring that returns to its place, write a `generic-constraint`** with the hair bone as `bodyA`, `linearStiffness`, `linearDamping` and this frame: `<frameInA><basis x="0" y="0" z="0" w="1"/><origin x="0" y="0" z="0"/></frameInA>`. Without the frame the joint sits at the node of `bodyB`, and the bone swings around that. Under full gravity the bone still hangs 3 units low or more at 60 steps a second, because of the limit on stiffness above; a smaller `gravity-factor` lessens that. It works in all versions.

smp-sim uses the plugin's own code for them, and every step of these springs in K3, E1 and E2 agrees with the recording.

## Licences

GPL-3.0-or-later, see `LICENSE`. `cpp/shim.cpp` follows the plugin's own code (GPL-3.0), and `vendor/fsmp` is part of it, from commit 30e8653, with its `LICENSE` and `EXCEPTIONS`. Bullet is under the zlib licence, `vendor/bullet3/LICENSE.txt`; the plugin's change to it is made by `vendor/apply_spring_change.py`.
