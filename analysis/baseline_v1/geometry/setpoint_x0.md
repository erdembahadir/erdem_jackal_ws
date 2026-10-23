Belt 1.40 m long (rear end x = -0.70, front edge x = +0.70), motor hood 0.40 m directly in front of the belt (its rear face at x = +0.70 is the first obstacle in front; uprights at x = 1.00 and the console are behind it). Robot 0.508 m long with fenders, base_link at its centre.
Free travel of base_link: rear x >= -0.446, front x <= +0.446 (+-0.446 m about the belt centre).

Worst excursions of the PID estimate (v1.1, belt on, ground truth): forward +140 mm, rearward -198 mm.

| x0 [m] | margin to hood at worst forward [mm] | margin to belt end at worst rearward [mm] | min [mm] | hood clearance >= 100 mm |
|---|---|---|---|---|
| -0.05 | 356 | 198 | 198 | yes |
| +0.00 | 306 | 248 | 248 | yes |
| +0.02 | 286 | 268 | 268 | yes |
| +0.03 | 276 | 278 | 276 | yes |
| +0.05 | 256 | 298 | 256 | yes |
| +0.10 | 206 | 348 | 206 | yes |
| +0.15 | 156 | 398 | 156 | yes |
| +0.20 | 106 | 448 | 106 | yes |
| +0.25 | 56 | 498 | 56 | no |
| +0.30 | 6 | 548 | 6 | no |

Maximin: margins are equal at x0 = (rw - fw)/2 = +0.029 m (grid optimum +0.03 m, min margin 276 mm). The 10 cm hood rule only limits x0 <= +0.206 m. Proposal: x0 = +0.03 m.
