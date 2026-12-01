# AGENTS.md

- Maintain `main.m` as the route simulation entry point and `motor_response.m` as the motor step-response entry point.
- Keep steering, motor models, and differential-drive kinematics readable. Document units, reference frames, time steps, and the distinction between simulated and firmware parameters.
- Preserve the route geometry, controller gains, and integration timing during refactors. Report behavioral differences when the task requires tuning or model changes.
- Preserve the provenance of archived results. Simulink caches are generated files. Keep measured or simulated evidence separate from acceptance limits.
- Use English for comments, figure labels, and reports. Run MATLAB or Simulink only when requested.
