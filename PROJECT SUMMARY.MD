# LineBot Straightness Tuning Summary

## Goal
- Drive ~1m forward and ~1m reverse with minimal curve and reliable stop behavior.
- Keep endpoint behavior stable (no long stall near finish, no large final heading drift).

## Current Firmware Snapshot
- File: `LineBot_1m_Straight/LineBot_1m_Straight.ino`
- Key current settings:
  - `A_MAX_TPS2 = 1000`
  - `KV_Q10_FWD_LAUNCH = 320`
  - `KS_FF_FWD_LAUNCH = 16`
  - `K_SYNC_NUM_P = 9`
  - `K_SYNC_NUM_D = 7`
  - `SYNC_LIMIT_TPS = 50`
  - `HEADING_ACTIVE_TPS = 100`
  - `STRAIGHT_TRIM_TPS = 1`
  - Stall guard near endpoint enabled (`STALL_GUARD_*`)

## What We Learned (High Confidence)

### 1) Endpoint stall behavior improved a lot
- Previous runs had long near-end dithering/stall behavior.
- Current controller reliably reaches stop phase (`phase=3`) without hanging.
- The stall guard + creep handling + launch FF changes were useful.

### 2) Straightness still has persistent residual bias
- In latest runs, endpoint mismatch remains (A/B do not converge cleanly).
- A repeated pattern remains: small but consistent left/right bias survives most gain/trim combinations.
- Static trim value changes (`10`, `6`, `4`, `2`, `1`, `0`, back to `1`) did not produce robust, repeatable improvement across runs.

### 3) Static trim alone is not a robust solution
- Sign and size of residual error varied between runs.
- A single constant trim is over-sensitive to battery state, friction, launch transient, and low-speed regime.
- Conclusion: trim can only be a tiny final bias, not the primary straightness mechanism.

### 4) Low-speed region is the hardest part
- Most visible curve residue appears during decel/approach to stop.
- Existing sync correction gets scaled by command speed; this helps stability but weakens correction near the end.
- Lowering `HEADING_ACTIVE_TPS` helped keep more correction active at low speed, but did not fully solve drift.

## Final Run Review (Tonight)
- Overall: better than early attempts, but still not good enough for “straight enough” target.
- Positive:
  - No catastrophic curve.
  - No endpoint lockup.
  - Control timing remains healthy.
- Remaining issue:
  - Residual A/B path mismatch is still present in both forward and reverse segments.
  - Straightness quality is not yet consistently repeatable.

## Why Current Approach Plateaued
- Current outer sync law is PD on wheel mismatch.
- Plant has direction-dependent, speed-dependent asymmetry.
- PD-only mismatch correction + constant trim cannot reject slow-varying bias well.
- We are effectively chasing run-to-run changes manually.

## Recommended Fundamental Direction (Next Session)

### A) Move from PD-only sync to PID-like heading sync
- Keep current `P` and `D`.
- Add a **small integral term on mismatchDist** (with clamp/anti-windup).
- Integrator should be active mainly when robot is moving above a small threshold and not saturated.
- This lets controller auto-cancel persistent bias instead of requiring manual trim changes.

### B) Separate calibration by direction/speed zone
- Keep separate forward/reverse FF parameters.
- Add optional low-speed-specific correction path for final approach.
- Avoid using a single global static trim as primary correction.

### C) Keep static trim near zero
- Use `STRAIGHT_TRIM_TPS` only for tiny residual bias after integral sync is in place.
- Suggested starting point after integral is added: trim `0` or `1` only.

## Practical Next Test Plan
1. Implement sync integral term with hard limits and reset each segment.
2. Start with conservative integral gain and keep `K_SYNC_NUM_P=9`, `K_SYNC_NUM_D=7`.
3. Run 3 repeated forward+reverse tests on same battery condition.
4. Compare endpoint A/B mismatch and visual curve consistency.
5. Only then revisit tiny static trim.

## Suggested Success Metrics
- Forward endpoint encoder mismatch: target within ~`±5` ticks.
- Reverse endpoint mismatch: target within ~`±5` ticks.
- No endpoint stalling and no large visible arc in either direction.
- Repeatability across at least 3 consecutive runs.

## Session Resume Notes
- The main blocker is no longer “finish stall”; it is **residual heading bias robustness**.
- Next work should focus on controller structure (add integral bias rejection), not more large trim sweeps.
