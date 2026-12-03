# All-PLA two-camera hand-tracking rig

Everything structural is printed in PLA. It's sized for a Bambu A1, P1S or X1: every part fits the
256 mm build volume, and the tallest is 250 mm. The rig is an "L-tower": one post at the back-left
corner, a beam over the top for the TOP camera, a short arm for the SIDE camera, and an L-shaped foot.
It is set up for a right-handed user, so the side camera is on the left, the thumb side.

- **Size:** 76 cm wide, 36 cm deep, 82 cm tall.
- **Filament:** about 1.7 kg of PLA. Buy two 1 kg spools.
- **Printed parts:** 24, plus 2 small fit-test pieces.

## How it goes together

- **Tube joints.** Each 40 mm square tube section has a socket at the bottom and a plug on top. Slide a
  socket over the next plug until it sits on the shoulder. Then tighten the two M4 screws on the socket's
  pads. They thread through captive nuts and push the plug into the far corner, which takes out all the
  wobble. The joints come apart again whenever you like.
- **Branches.** The beam and the side arm hang off *clamps*. Each clamp is two plates squeezed around the
  post with four M4 bolts. The camera mounts clamp on the same way, so everything slides to adjust, just
  like the aluminium slot version.

## Print this first: fit test (about 1.5 hours)

Print `fit_test_x2.stl` twice and push one into the other:

- **Plug slides in snugly:** you're good.
- **Plug won't go in:** sand the plug lightly, or in Bambu Studio set *X-Y hole compensation* to 0.1 mm and
  reprint the test.
- **Plug is a little loose:** that's fine. The screws take up up to about 1 mm of slack.

## Print list

| File | Qty | Used for |
|---|---|---|
| `segment_220_x7.stl` | 7 | post x2, beam x3, side arm x1, left foot x1 |
| `segment_200_x3.stl` | 3 | post x1, back foot x2 |
| `post_top_125_x1.stl` | 1 | top of the post (no plug) |
| `base_node_x1.stl` | 1 | corner block under the post |
| `branch_clamp_x2.stl` | 2 | elbow (holds the beam) and tee (holds the side arm) |
| `clamp_back_x4.stl` | 4 | back plates for all four clamps |
| `tilt_clamp_x2.stl` | 2 | camera tilt bases |
| `camera_cradle_x2.stl` | 2 | holds each camera board |
| `foot_cap_x2.stl` | 2 | ends of the two feet |

**Settings (Bambu Studio, PLA, 0.4 mm nozzle, 0.2 mm layers, no supports):**

- **Tube sections** (`segment_*`, `post_top_*`): **6 wall loops** so the 2.4 mm walls print solid,
  15% infill, and a **5 mm brim**, because they're tall. Print them standing as exported (socket down).
- **Everything else:** 4 wall loops, 35% infill.
- **Base node:** its two side sockets have 35 mm bridged ceilings. Bambu's default bridging handles them,
  and there's 0.8 mm of headroom in case the ceiling sags a little.
- **Print time:** roughly 50-80 hours in total on a P1S or X1, and longer on an A1. Most of that is the
  11 tube sections, at 3-5 hours each.

## Hardware

| Item | Qty |
|---|---|
| M4 x 12 socket-head screws (joint set screws) | 26 (buy 30) |
| M4 x 60 socket-head screws (clamps) | 16 |
| M4 hex nuts | 42 (buy 50) |
| M5 x 30 socket-head screws (camera pivot + lock) | 4 |
| M5 nylon-insert lock nuts | 4 |
| M5 washers | 8 |
| M2.5 x 10 brass standoffs, male-female | 8 |
| M2.5 nuts | 8 |
| M2.5 x 6 screws | 8 |
| C-clamps (desk clamps) | **2, required** |
| Small zip ties | ~10 |

## Assembly (dimensions on `build_drawing.pdf`)

1. **Nuts first.** Drop an M4 nut into every slot on the pads and on the base node. On the node, the
   nuts for the two downward screws slide in from the sides. Start each M4 x 12 screw two turns into its
   nut so the nut can't fall out, and keep the screw tip out of the socket for now.
2. **Feet.** Join the two 200 mm sections into the back foot, plug it into the base node's long arm
   (pointing right), and put a foot cap on the end. Plug the left-foot 220 mm section into the node's
   other arm (pointing toward you) and cap it. Tighten every set screw until it's snug. Don't crank them.
3. **Post.** Stack onto the node's top plug: 220, 220, 200, then the 125 mm top section. Tighten as you go.
4. **Tee clamp (side arm).** Put a branch clamp on the post's **front** face with the socket facing you,
   centred **355 mm** above the desk. Put a back plate on the rear face (nut pockets facing out) and
   fit four M4 x 60 bolts. Tighten the bolts evenly, a little at a time.
5. **Elbow clamp (beam).** Put a branch clamp on the post's **right** face, centred **770 mm** above the
   desk (beam underside at 750), with a back plate on the left face.
6. **Beam.** Plug three 220 mm sections into the elbow, chained to the right. **Side arm:** plug one
   220 mm section into the tee.
7. **Cameras.** Mount each board in its cradle the same way as before: standoffs through the 34 mm
   holes, nuts behind, cable through the window. Then:
   - **TOP:** clamp a tilt clamp under the beam, centred **630 mm** right of the post's centreline, with a
     back plate on top. Tilt it **28° back toward you**.
   - **SIDE:** clamp a tilt clamp on the side arm's **right** face, centred **205 mm** in front of the
     post's centreline, with a back plate on the left face. Tilt it **18° down**.

   The tilt clamp's long side runs along the tube. Use the pivot bolt plus the lock bolt in the curved
   slot, as before, and set the angles with a phone level app.
8. **Clamp it to the desk.** Put one C-clamp on the back foot near its cap and one on the base node or
   the left foot. **This isn't optional.** Most of the weight sits at the back, so a light push on the top
   of the post tips the rig backward unless it's clamped.
9. **Cables.** Zip-tie them along the tubes.

Once it's built, run `desk_test.py`, then slide or tilt the camera clamps to fine-tune.

## What I checked in the CAD

- **Fit:** no part overlaps any other, and every clamp sits on plain tube, clear of the joints.
- **Camera view:** at these positions, both cameras see the whole 20 cm workspace, plus your palm
  wherever your pinch point is inside it. Knuckles measure about 125 px across. The two views are about
  70° apart.
- **Printing:** every part is oriented to print without supports. The only overhangs are short bridges
  over holes and the node's socket ceilings.
- **Weight:** about 1.3 kg built. The centre of mass sits about 7 cm inside the back edge of the
  footprint, which is why the desk clamps are needed.

I haven't printed this design. The 0.3 mm plug clearance per side suits a well-tuned Bambu, so start
with the fit test.

**Left-handed?** The design needs to be mirrored, with the side camera on the right.

## Coordinates (for the CAD only)

X points to your right, Y away from you, Z up. The origin is on the desk under the centre of the hand
workspace. The calibration board will define the real reference frame later.
