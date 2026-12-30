# MATLAB and Simulink sources

The original files are preserved in [`matlab/`](matlab/) and [`simulink/`](simulink/). The source script and model were copied without changing their contents.

## MATLAB script

[`matlab/solar_tracker_new_pid.m`](matlab/solar_tracker_new_pid.m) builds the DC motor position transfer function, driver and local LDR gains, filtered PID controller, and closed-loop models. It plots motor and effective-plant step responses, closed-loop response, LDR error, panel angle, root locus, Bode stability margins, encoder estimates, tolerance band, and P/PI/PID comparisons. It prints performance metrics and attempts to save a MAT file and parameter CSV beside the script.

The script requires MATLAB and Control System Toolbox for `tf`, `pid`, `feedback`, `pole`, `step`, `stepinfo`, `rlocus`, and `margin`. It also uses standard MATLAB plotting and table functions. The supplied Simulink file identifies MATLAB/Simulink R2021a as its save version; use that version or a compatible newer release. Run the script from MATLAB with:

```matlab
run('solar_tracker_new_pid.m')
```

The script is a continuous-time, linear model. It is not the Arduino's sampled, hysteretic pulse controller. The script specifies simulated PID gains (0.8870, 0.00475, 0.4744), `Tf = 0.02`, motor parameters, and local LDR sensitivity. Its main response plots use a 20 s time vector, while the report describes a 40 s simulation; the difference should be resolved when reproducing the report. These are model inputs from the supplied source, not verified physical motor measurements.

## Simulink model

[`simulink/Solar_Tracker_PID_Simulink.slx`](simulink/Solar_Tracker_PID_Simulink.slx) is the supplied Simulink model. Open it in MATLAB/Simulink R2021a or a compatible newer version. The binary model was not edited. The MATLAB script separately documents the mathematical plant, PID configuration, and analysis plots. Inspect and run the model in Simulink to establish its exact blocks, configuration, and outputs; these details are not inferred from the filename.

## Source limitations

The MATLAB script computes its own performance values when run. The report's earlier numbers are not independently reproduced here. No raw measurement logs were supplied. The script uses positive `Gp = Ks*Ka*Gm`, while the earlier ODT-derived notes record a negative local sensor relation. Check sensor polarity and sign convention against the physical wiring.
