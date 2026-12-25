# Battery holder with more room at the hips (not used)

> Do not print this one. The standard holder clears the servos since it sits 4.5 mm further forward, and it keeps its full grip.

`battery_holder_relief` can replace `battery_holder`, front and rear. **It has not been printed or fitted yet.**

At full hip swing a drive servo comes close to the inner end of the nearest rail clip. Here the outer half of each clip is cut away over its first 6 mm. The rest of the clip still snaps onto the rail over 4 mm, and the inner half still rests on it over the full 10 mm. The plate, the strap slots, the battery position and the place on the rails are the same. Both ends are cut, so it fits either way round.

| Smallest gap between servo and holder, all four legs | Standard | More room |
| --- | ---: | ---: |
| Hip 30° outwards | 0.84 mm | 2.96 mm |
| Hip 32° outwards, the limit in the simulation model | 0, they touch | 2.64 mm |
| Hip 35° outwards | 0, they touch | 1.83 mm |

These are distances between meshes on the computer, exported within 0.02 mm.

The clips hold less of the rail than the standard ones, so their grip is the open question. That is why the standard holder is still the default. Print it with the flat side on the bed. Before you rely on it, check that all four clips snap on and hold with the battery strapped in, and swing each leg to its limits by hand.

Made by `../source/battery_holder_relief.py`. To repeat the measurement, run `swing_parts.py` and then `swing_gap.py` from the same folder.
