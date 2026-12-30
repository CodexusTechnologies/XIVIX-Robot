# Assembly: XIVIX Mini

Files: `mechanical/print/mini/`. Shells come in a front and a back half.

## Print

| Parts | Material | Settings |
|---|---|---|
| White shells | PLA or PETG, glossy white | 0.12 mm layers, 3 walls, 20 % infill |
| Knee brackets | 2 mm aluminium 5052 sheet, cut and bent | print one in PETG first to check the fit |
| Waist and neck covers | black PETG | 0.16 mm, 3 walls |

Print one thigh first and test-fit a servo. Holes shrink; adjust the slicer, not the CAD. For a gloss like the concept: fill, sand to 800 grit, white gloss, clear coat. Smoke-black acrylic or gloss paint for the visor.

This first release has shells, motor pockets and the knee brackets. Screw posts, cable channels, the rods and the remaining motor brackets still have to be added in FreeCAD after the first test print.

## Build

1. Set each servo's ID from the [joint map](05-joint-map.md) and 3 Mbit/s with DYNAMIXEL Wizard. One servo connected at a time. Label it.
2. Move every servo to its centre before fitting the horn.
3. Build one leg: foot, ankle, shin, knee, thigh, hip. Both ankle servos sit in the calf and the hip-roll servo sits in the thigh. Each rod ends on the axis of the neighbouring joint, so the two motions do not mix. Keep rods parallel and crank arms equal (1:1). The elbow works the same way from the upper arm, the wrist from the forearm. Chain each wrist servo onto its arm cable; the board needs no extra connector. Move it by hand through its full range. No cable may pull.
4. Test that leg on the bench. Build the second leg, then arms, then head.
5. Fit the Brain board behind the chest, battery behind it, e-stop where a hand can hit it.
6. Connect: J4 left leg, J5 right leg, J6 left arm, J7 right arm, J8 head, J10 and J11 feet.
7. Do the board bring-up, then calibrate the zero positions on the stand.
8. Close the shells last.
