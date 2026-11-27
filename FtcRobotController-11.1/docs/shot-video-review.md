# Shot video review

## November 20, 2026: 90 cm, 3170 RPM

The operator confirmed that `IMG_6362.mov`, `IMG_6363.mov`, and `IMG_6364.mov` were captured at 240 fps at the original 90 cm release-to-opening distance, with the turret at 0° and the shooter set to 3170 RPM. The exports present exactly 30 frames per playback second. The ball tracks in `IMG_6362` and `IMG_6363` show no obvious frame skips or speed changes through the shot windows, consistent with an 8× slowdown. The times below assume one exported frame per original capture during those windows; they do not use the 30 fps playback clock as real time. The red rim in the image is a proxy for the opening plane, so perspective adds uncertainty beyond the frame brackets.

| Clip | Shot | Release frames | Apparent entry frames | Estimated flight time |
| --- | --- | --- | --- | --- |
| IMG_6362 | 1 | 80–84 | 188–193 | 0.433–0.471 s |
| IMG_6362 | 2 | 92–96 | 228–233 | 0.550–0.588 s |
| IMG_6362 | 3 | 108–112 | 232–237 | 0.500–0.538 s |
| IMG_6363 | 1 | 668–672 | 760–774 | 0.367–0.442 s |
| IMG_6363 | 2 | 684–688 | 787–800 | 0.413–0.483 s |
| IMG_6363 | 3 | 696–700 | 801–816 | 0.421–0.500 s |
| IMG_6363 | 4 | 705–709 | 863–877 | 0.642–0.717 s |

Frame indices are zero-based. For `IMG_6362`, three of four launched balls appear to stay in the red goal; the fourth deflects off the rim and falls outside. The median of the three retained-shot bracket midpoints is 0.519 s, rounded to **0.52 s** for the provisional 90 cm row. `IMG_6363` also shows three balls retained and one falling outside, but overlapping tracks obscure which ball escaped. Its entry cues show the spread across the same setup without assigning a pooled scoring time. In `IMG_6364`, multiple balls advance together by much larger distances per frame beginning around frame 2231, consistent with a speed change before goal entry. That clip is excluded from the time estimate.

The operator separately reported moving the robot 66 cm right from the old position and hitting the goal with the turret set to 25°. The three videos were filmed before that move. The 66 cm is lateral displacement, so it does not establish release-to-goal range or document a shot while the chassis is moving. The second row still needs the tape-measured release-to-opening distance, RPM setting, and flight time for a successful shot from that position.

## November 18, 2026: 90 cm, 3150 RPM

The `att.KtDR…mp4` side-view clip gives the clearest view of ball release and entry. All four shots appear to score. The exported frame timestamps are roughly 8.3 ms apart near the ends of the clip and 33.3 ms apart during the shots, consistent with a 120 fps recording slowed about 4× over that section. Consecutive frames show ball motion. This does not establish the original capture rate or export settings.

The operator confirmed this clip was filmed at 90 cm horizontally from the ball-release point to the opening, with a shooter setting of 3150 RPM and official FTC game balls. Two motors drive one flywheel. The reported motor speed was 3125–3175 RPM; separate ranges for the two encoders were not supplied.

| Shot | Release frames | Apparent entry frames | Flight time if captured at 120 fps |
| --- | --- | --- | --- |
| 1 | 163–165 | 230–234 | 0.542–0.592 s |
| 2 | 170–172 | 243–246 | 0.592–0.633 s |
| 3 | 175–177 | 249–253 | 0.600–0.650 s |
| 4 | 179–181 | 254–258 | 0.608–0.658 s |

Frame indices are zero-based in decoded video order. The lower bound uses the latest release and earliest apparent entry; the upper bound uses the earliest release and latest apparent entry. The oblique angle adds uncertainty beyond those brackets because the ball's overlap with the rim in the image does not show exactly when it crosses the opening plane. Use about 0.6 s only as a provisional estimate. Do not use the roughly 2.2–2.6 s elapsed in playback as physical flight time if the clip was slowed.

The `att.DtTN…mov` clip has about 29 frames per playback second. First visible ball to apparent lip contact takes 0.585–0.655 s in the clip, but the frame cuts off the release and the rear view obscures entry. The `att.nI_ga…mp4` clip has about 30 frames per playback second; the same rear view makes release and entry hard to distinguish, especially with several balls in flight. Neither clip establishes a separate calibration row.

The side-view clip's original capture frame rate remains unknown. The November 20 clips provide the timing estimate used for the first row. The two motor encoders can be checked together when validating automatic readiness. Automatic firing and motion settings are unchanged.
