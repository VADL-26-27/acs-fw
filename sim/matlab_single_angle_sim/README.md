# MATLAB single-precision single-actuation flight simulation

Extract the ZIP and set MATLAB's current folder to this directory. Run:

```matlab
[states, summary] = run_full_flight("K1800", 0, 1900, true, true);
disp(summary)
verify_rk4_suite
```

The arguments are motor (`"K1800"` or `"L1720"`), optional altitude floor in feet above the pad (0 disables the floor), target apogee in feet above the pad, enable ACS, and show plots. The drag lookup and both motor curves are included.

The flight simulation advances at 0.001 s. During ascent, the simulated IMU logs at 100 Hz and provides specific force and roll rate alongside ideal altitude and vertical-speed estimates. The simulation supplies its modeled motor cutoff as a flag. Every fifth IMU sample, the 20 Hz controller checks for cutoff and upward speed from 300 through 330 ft/s. It chooses a command once, holds it through ascent, and the fin model moves toward it at each 0.001 s flight step. If no eligible sample occurs, the command stays at zero and the decision fields are NaN.

At the decision tick, the selector predicts apogee for each angle in the drag table within the servo travel limit. It commands the angle with the smallest absolute apogee error, favoring the smaller deflection on a tie. Each forecast integrates height, vertical velocity, and actual fin angle with classical RK4 using a separate 0.01 s time step. As the simulated servo moves between angles, drag uses the nearest angle row, choosing the lower row at an exact midpoint. Drag still interpolates between speed columns within the selected row. The last RK4 step is refined to locate zero vertical speed.

`summary` includes cutoff time, decision time, decision speed, selected command angle, predicted apogee, and simulated apogee. `states.imu` contains the ascent samples. `states.controller_tick` and `states.angle_selected_now` mark the controller evaluations and decision on the full simulation timeline.

## Constant density and precision

Ascent, descent, drag-scale adaptation, and the RK4 predictor use one fixed density of 1.225 kg/m^3. Change it in +acs_model/constant_density.m. The one-shot flight calculations, controller state, drag table, thrust samples, and RK4 states use MATLAB single (32-bit floating point). Array indices and counters can retain MATLAB's ordinary numeric types.

The supplied runner defaults to an 800 ft altitude floor and a 2,000 ft apogee target. The example above sets these explicitly for a comparison run. Edit params.deploy_speed in acs_controller.m to change the velocity window in ft/s.

The shared ACS model defaults are in acs_parameters.m. The flight runner supplies the selected vehicle's dry mass and drag reference area.
