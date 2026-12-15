# PHASE1 C2 recognition experiment

This directory contains the camera latest-frame pipeline tested on NUC `i` in December 2026. C1 and C2 used the **same executable and source**; their only experimental runtime difference was `--infer-requests=1` versus `2`. This directory records the C2 command explicitly.

From this directory, after building `mt_auto_aim_debug`:

```bash
bash run_phase1.sh
```

`--recognition-only` keeps CAN control and shooting disabled. `--disable-dt-gap-reset` disables only the experimental Tracker reset for `dt > 100 ms`; the actual `dt` still reaches the existing Tracker/EKF. The default behavior without this flag keeps the prior reset rule.

The camera queue holds one frame and drops the oldest on overflow. The detector holds one replaceable pending frame and at most two exclusive running request slots in this mode. Results with an older observation timestamp than the last delivered result are dropped and counted; a running request never shares its input buffer with the pending frame. The session records host steady timestamps, drop/late-result counters and shutdown residuals. Device exposure time remains unaligned with the host clock.

In nine paired NUC sessions, C2 increased FPS and reduced Image Age relative to C1, but reached the CPU thermal limit in all nine C2 sessions and used more CPU. This is a recognition-only experiment. Continuous operation and closed-loop aiming still need separate validation before deployment.

Offline checks: `./build/recognition_async_test --mock` and `./build/recognition_async_test configs/standard4.yaml`. At import, the 238-file directory snapshot matched the post-headless-fix NUC source manifest. Subsequent changes are documentation and `run_phase1.sh`; the tested business source is unchanged.
